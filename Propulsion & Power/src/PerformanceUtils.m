% Library of static performance methods, called as
% PerformanceUtils.<method>(...). The main ones, in the order
% simulateConfiguration.m uses them:
%   stallSpeed            speed where lift at CLmax equals weight
%   thrustPowerAvailable  thrust and power vs speed and RPM from prop data
%   thrustPowerRequired   drag and power required vs speed
%   excessThrustPower     available minus required
%   plotExcess            surface plots of excess thrust and power
%   powerState            RPM, throttle, current and battery power to make
%                         a required thrust at a speed
%   feasibleState         powerState, or the nearest thrust the system can
%                         deliver if the one asked for is out of reach
%   maxThrustState        operating point at max RPM
%   printPowerState       prints a state and warns about current limits
%   phaseEnergy           energy, average and peak power over a phase
% -------------------------------------------------------------------------
% Dependencies
%   1) MotorPropAssy.m and ESC.m (power states)
%   2) AeroModel.m (thrustPowerRequired)
% -------------------------------------------------------------------------
% Assumptions
%   1) Motor model: V = RPM / kv + I R and I = Io + PShaft / (RPM / kv),
%       with the calibrated REff and IoEff when the assembly has them
%   2) Throttle is the PWM fraction of battery voltage the motor needs
%   3) Thrust is shared equally between motors, and installed losses
%       remove a fixed fraction of prop thrust
% -------------------------------------------------------------------------
% Comments
%   1) All methods use SI units (m/s, N, W, A, V) unless stated otherwise.
%       Convert from ft/s, lbf, etc. where they're called
%   2) Infeasible power states return feasible = false and NaN values
%       rather than erroring
% -------------------------------------------------------------------------
% Sources
%   None listed yet
% -------------------------------------------------------------------------
% Document Version 1.0
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github), partially with Claude
% Opus 5.5 (Medium)
% -------------------------------------------------------------------------
classdef PerformanceUtils
    properties (Constant)
        ft_per_m = 3.281;   % ft/m, same factor used in simulateConfiguration.m
        N_per_lbf = 4.448;  % N/lbf, same factor used in simulateConfiguration.m
    end

    methods (Static)

        function state = powerState(assy, bc, v, TReq, esc, args)
        % Steady operating point for the propulsion system at one airspeed
        % and one required total thrust (e.g. cruise: TReq = drag at v).
        % Finds the RPM at which the prop supplies the required thrust,
        % then back-calculates motor and ESC electrical quantities.
        % Throttle is the PWM fraction of battery voltage.
        % -----------------------------------------------------------------
        % Arguments
        %   assy = MotorPropAssy (scalar)
        %   bc   = battery config field name, e.g. "Battery3S"
        %   v    = airspeed, m/s
        %   TReq = total required thrust across all motors, N
        %   esc  = ESC object (uses eta)
        %   numMotors = number of motors, default 2
        %   thrustLossFraction = installed + sweep losses, fraction of
        %       prop thrust lost, default 0
        % Returns struct with fields:
        %   feasible, RPM, PShaft (total, W), IMotor (per motor, A),
        %   VMotor (V), throttle (0-1), PElecMotors (W),
        %   PBattery (W, includes ESC losses), IBattery (A, = PBattery/V),
        %   withinCurrentLimits, PLossMotors (W, no-load + winding losses of
        %   all motors), PLossESC (W)
        % Infeasible points (thrust not reachable at this speed, or
        % throttle > 1) return feasible = false, with NaN where undefined.
        % -----------------------------------------------------------------
            arguments
                assy (1,1) MotorPropAssy
                bc (1,1) string
                v (1,1) double
                TReq (1,1) double
                esc (1,1) ESC
                args.numMotors (1,1) double = 2
                args.thrustLossFraction (1,1) double = 0
            end

            state = struct("feasible", false, "RPM", NaN, "PShaft", NaN, ...
                "IMotor", NaN, "VMotor", NaN, "throttle", NaN, ...
                "PElecMotors", NaN, "PBattery", NaN, "IBattery", NaN, ...
                "withinCurrentLimits", false, "PLossMotors", NaN, "PLossESC", NaN, ...
                "TTarget", TReq, "table", [], "anchor", [], "calibrated", false);

            bcData = assy.perfData.(bc);
            fields = string(fieldnames(bcData));
            blockNames = fields(startsWith(fields, "RPM") & fields ~= "RPMmax");
            RPMs = str2double(erase(blockNames, "RPM"));
            [RPMs, order] = sort(RPMs);
            blockNames = blockNames(order);

            % Thrust and shaft power each RPM block gives at this speed, plus
            % the speed where each block's thrust reaches zero (same definition
            % as thrustPowerAvailable) and the shaft power there
            TBlock = nan(size(RPMs));
            PBlock = nan(size(RPMs));
            vZeroT = nan(size(RPMs));
            PZeroT = nan(size(RPMs));
            for k = 1:numel(RPMs)
                blk = bcData.(blockNames(k));
                TBlock(k) = interp1(blk.v, blk.T, v);
                PBlock(k) = interp1(blk.v, blk.P, v);
                [~, iZero] = min(blk.T(blk.T >= 0));
                vZeroT(k) = blk.v(iZero);
                PZeroT(k) = blk.P(iZero);
            end
            % Blocks at or past their zero-thrust speed at v aren't usable
            valid = ~isnan(TBlock) & ~isnan(PBlock) & TBlock >= 0;

            TPerMotor = TReq / args.numMotors / (1 - args.thrustLossFraction);

            RPMTab = RPMs(valid);
            TTab = TBlock(valid);
            PTab = PBlock(valid);
            % The highest-RPM block that's out of range at v makes ~0 thrust
            % there. Anchor the table at 0 N, at the RPM (and shaft power)
            % interpolated between that block and the lowest usable block
            lo = find(~valid, 1, "last");
            if ~isempty(lo) && lo < numel(RPMs) && valid(lo + 1)
                frac = (v - vZeroT(lo)) / (vZeroT(lo + 1) - vZeroT(lo));
                state.anchor = struct("RPMLo", RPMs(lo), "RPMHi", RPMs(lo + 1), ...
                    "vZeroLo", vZeroT(lo), "vZeroHi", vZeroT(lo + 1), ...
                    "PZeroLo", PZeroT(lo), "PZeroHi", PZeroT(lo + 1));
                RPMTab = [RPMs(lo) + frac * (RPMs(lo + 1) - RPMs(lo)); RPMTab];
                TTab = [0; TTab];
                PTab = [PZeroT(lo) + frac * (PZeroT(lo + 1) - PZeroT(lo)); PTab];
            end

            % Thrust and shaft power per motor vs RPM at this speed, kept for
            % the calculation trace
            state.table = struct("RPM", RPMTab, "T", TTab, "P", PTab);

            % A thrust that is only over the top of the table by rounding
            % counts as the top of the table
            if ~isempty(TTab) && TPerMotor > max(TTab) && TPerMotor <= max(TTab) * (1 + 1e-9)
                TPerMotor = max(TTab);
            end

            % Need at least 2 points to interpolate, and TPerMotor inside range
            if numel(TTab) < 2 || TPerMotor < min(TTab) || TPerMotor > max(TTab)
                % error("Speed %.2f m/s not reachable at any RPM value for assy with motor %s, prop. %s, and battery config. %s", v, assy.motor.name, assy.propeller.name, bc);
                return;
            end

            RPM = interp1(TTab, RPMTab, TPerMotor);
            PShaftPerMotor = interp1(RPMTab, PTab, RPM);

            % Motor model, with the config's constants unless the assembly
            % was calibrated to its bench test (MotorPropAssy.calibratePowertrain)
            motor = assy.motor;
            REff = motor.R;
            IoEff = motor.I_o;
            etaESC = esc.eta;
            if isfield(bcData, "calibration")
                REff = bcData.calibration.REff;
                IoEff = bcData.calibration.IoEff;
                etaESC = bcData.calibration.etaESC;
            end
            EMF = RPM / motor.kv;
            IMotor = PShaftPerMotor / EMF + IoEff;
            VMotor = EMF + IMotor * REff;
            throttle = VMotor / bcData.V;
            PElecMotors = args.numMotors * VMotor * IMotor;
            PBattery = PElecMotors / etaESC;

            state.RPM = RPM;
            state.PShaft = PShaftPerMotor * args.numMotors;
            state.IMotor = IMotor;
            state.VMotor = VMotor;
            state.throttle = throttle;
            state.PElecMotors = PElecMotors;
            state.PBattery = PBattery;
            state.IBattery = PBattery / bcData.V;
            % Motor losses are electrical power in minus shaft power out
            % (no-load plus winding), ESC losses are battery power minus
            % what reaches the motors
            state.PLossMotors = PElecMotors - state.PShaft;
            state.PLossESC = PBattery - PElecMotors;
            state.withinCurrentLimits = IMotor <= motor.I_max && IMotor <= esc.Icont;
            state.feasible = throttle <= 1 + 1e-9; % tolerance for rounding
            state.calibrated = isfield(bcData, "calibration");
        end

        function [energyWh, PAvg, PPeak] = phaseEnergy(P, fraction, duration)
        % Energy drawn from the battery over one ConOps phase, given the
        % phase's mix of operating modes.
        % -----------------------------------------------------------------
        % Arguments
        %   P        = battery power of each mode/load, W (vector). Include
        %               propulsion modes, servos, receiver, etc. as
        %               separate entries
        %   fraction = fraction of the phase duration each entry is active
        %               (same size as P, each 0-1). Entries are independent,
        %               so they don't need to sum to 1 (a receiver is on
        %               100% of the time alongside propulsion)
        %   duration = phase duration, s
        % Returns
        %   energyWh = energy over the phase, Wh
        %   PAvg     = time-averaged power, W
        %   PPeak    = worst-case instantaneous power, W (sum of all
        %               entries that could be on at once is conservative;
        %               this returns the max single entry plus any entry
        %               with fraction == 1, i.e. always-on loads)
        % -----------------------------------------------------------------
            arguments
                P (:,1) double
                fraction (:,1) double
                duration (1,1) double
            end

            if numel(P) ~= numel(fraction)
                error("P and fraction must be the same size, got %d and %d\n", numel(P), numel(fraction));
            end
            if any(fraction < 0 | fraction > 1)
                error("fraction entries must be between 0 and 1\n");
            end

            PAvg = sum(P .* fraction);
            energyWh = PAvg * duration / 3600;

            alwaysOn = fraction == 1;
            active = fraction > 0 & ~alwaysOn;
            PPeak = sum(P(alwaysOn));
            if any(active)
                PPeak = PPeak + max(P(active));
            end
        end

        function vstall = stallSpeed(W, rho, S, CLMax)
        % Speed at CLMax where L = W (level flight).
        % -----------------------------------------------------------------
        % Arguments (SI)
        %   W = weight, N
        %   rho = air density, kg/m^3
        %   S = planform area, m^2
        %   CLMax = max lift coefficient
        % Returns
        %   vstall = stall speed, m/s
        % -----------------------------------------------------------------
            vstall = sqrt(2 .* W ./ (rho .* S .* CLMax));
        end

        function available = thrustPowerAvailable(assy, bc, vMin, vCount, args)
        % Thrust and power available from the motor-prop assembly, swept
        % over speed for every RPM block in the assembly's performance data.
        % For each RPM block, speeds run from vMin to the speed at which
        % that block's prop makes no more (nonnegative) thrust. A block
        % whose max speed is below vMin is skipped (valid = false, and its
        % columns are NaN). Thrust and power are totals across all motors.
        % -----------------------------------------------------------------
        % Arguments
        %   assy   = MotorPropAssy (scalar)
        %   bc     = battery config field name, e.g. "Battery3S"
        %   vMin   = lowest speed to sweep, m/s (usually stall speed)
        %   vCount = number of speeds per RPM block
        %   numMotors = number of motors, default 2
        %   thrustLossFraction = installed thrust losses, fraction of prop
        %       thrust lost, default 0
        % Returns struct with fields (RPMBlockCount = number of RPM blocks)
        %   blockNames (RPMBlockCount x 1 string), RPM (1 x RPMBlockCount), valid (1 x RPMBlockCount logical),
        %   vPropMax (1 x RPMBlockCount, m/s), v (vCount x RPMBlockCount, m/s), T (N), PShaft (W),
        %   Pe (propeller efficiency), PA (power available = T.*v, W)
        % -----------------------------------------------------------------
            arguments
                assy (1,1) MotorPropAssy
                bc (1,1) string
                vMin (1,1) double
                vCount (1,1) double {mustBeInteger, mustBePositive}
                args.numMotors (1,1) double = 2
                args.thrustLossFraction (1,1) double = 0
            end

            bcData = assy.perfData.(bc);
            fields = string(fieldnames(bcData));
            blockNames = fields(startsWith(fields, "RPM") & fields ~= "RPMmax");
            RPMBlockCount = numel(blockNames);

            RPM = zeros(1, RPMBlockCount);
            vPropMax = zeros(1, RPMBlockCount);
            valid = false(1, RPMBlockCount);
            v = nan(vCount, RPMBlockCount);
            T = nan(vCount, RPMBlockCount);
            PShaft = nan(vCount, RPMBlockCount);
            Pe = nan(vCount, RPMBlockCount);

            for k = 1:RPMBlockCount
                blk = bcData.(blockNames(k));
                RPM(k) = str2double(erase(blockNames(k), "RPM"));
                % Speed at which prop can provide no more thrust. Values
                % near end of array might be negative, chop them off. Can
                % assume only the end of the array gets chopped
                posThrustMask = blk.T >= 0;
                [~, vpropmaxIdx] = min(blk.T(posThrustMask));
                vPropMax(k) = blk.v(vpropmaxIdx);
                % Can't sweep if stall speed is above this block's max speed
                if vMin > vPropMax(k)
                    continue;
                end
                valid(k) = true;
                v(:, k) = linspace(vMin, vPropMax(k), vCount)';
                T(:, k) = interp1(blk.v, blk.T, v(:, k));
                PShaft(:, k) = interp1(blk.v, blk.P, v(:, k));
                Pe(:, k) = interp1(blk.v, blk.Pe, v(:, k));
            end

            % Apply losses and number of motors
            T = T * args.numMotors * (1 - args.thrustLossFraction);
            PShaft = PShaft * args.numMotors;

            available = struct("blockNames", blockNames, "RPM", RPM, "valid", valid, ...
                "vPropMax", vPropMax, "v", v, "T", T, "PShaft", PShaft, ...
                "Pe", Pe, "PA", T .* v);
        end

        function req = thrustPowerRequired(v, geom, rho, aero)
        % Thrust and power required for level flight at each speed in v
        % (any array shape, NaN stays NaN). Uses L = W to get CL, then
        % trim angle of attack and drag coefficient from the aero model.
        % Speeds below the stall speed of the aero model (CL above its
        % CLmax) come back NaN.
        % -----------------------------------------------------------------
        % Arguments (SI, angles in rad)
        %   v        = speeds, m/s
        %   geom     = geometry struct in SI, with fields
        %       W (weight, N), S (planform area, m^2)
        %       Pass a copy with W set to the weight of the case being run
        %   rho      = air density, kg/m^3
        %   aero     = AeroModel (scalar), source of alpha and CD for each CL
        % Returns struct, each field the same shape as v:
        %   q (Pa), CL, alphaTrim (rad), CD, D (N), TR (N, = D), PR (W)
        % -----------------------------------------------------------------
            arguments
                v double
                geom (1,1) struct
                rho (1,1) double
                aero (1,1) AeroModel
            end

            q = 0.5 .* rho .* v.^2;
            W = geom.W;
            S = geom.S;
            CL = W ./ q ./ S;
            alphaTrim = aero.alphaOfCL(CL);
            CD = aero.CDofCL(CL);
            D = q .* CD .* S;
            req = struct("q", q, "CL", CL, "alphaTrim", alphaTrim, "CD", CD, ...
                "D", D, "TR", D, "PR", D .* v);
        end

        function state = feasibleState(assy, bc, v, TReq, esc, args)
        % powerState for modes where the thrust isn't pinned to a flight
        % condition (takeoff, climb, max speed, descent, approach). If TReq
        % can't be reached after installed losses, TReq is nudged in small
        % steps until the power state is feasible. Don't use for modes where
        % thrust must equal drag (cruise), where a different thrust would
        % mean a different flight condition.
        %   direction "down" (default): TReq is too high (above the prop
        %       table at this speed, or throttle above 1), lower it
        %   direction "up": TReq is too low (below the lowest RPM block at
        %       this speed), raise it
        % -----------------------------------------------------------------
        % Arguments: same as powerState, plus
        %   direction    = "down" or "up", default "down"
        %   stepFraction = fraction of TReq changed per step, default 0.005
        %       ("down" steps are linear, "up" steps compound)
        %   maxSteps     = most steps to try, default 100
        % Returns powerState's struct, plus fields
        %   TReq  = thrust asked for, N
        %   TUsed = thrust the returned state delivers, N (NaN if infeasible
        %           even after all steps)
        % -----------------------------------------------------------------
            arguments
                assy (1,1) MotorPropAssy
                bc (1,1) string
                v (1,1) double
                TReq (1,1) double
                esc (1,1) ESC
                args.numMotors (1,1) double = 2
                args.thrustLossFraction (1,1) double = 0
                args.direction (1,1) string {mustBeMember(args.direction, ["down", "up"])} = "down"
                args.stepFraction (1,1) double {mustBePositive} = 0.005
                args.maxSteps (1,1) double {mustBeInteger, mustBeNonnegative} = 100
            end

            maxSteps = args.maxSteps;
            if isnan(TReq)
                maxSteps = 0;
            end
            for k = 0:maxSteps
                if args.direction == "down"
                    TTry = TReq * (1 - k * args.stepFraction);
                else
                    TTry = TReq * (1 + args.stepFraction) ^ k;
                end
                state = PerformanceUtils.powerState(assy, bc, v, TTry, esc, numMotors = args.numMotors, thrustLossFraction = args.thrustLossFraction);
                if state.feasible
                    break;
                end
            end
            state.TReq = TReq;
            if state.feasible
                state.TUsed = TTry;
            else
                state.TUsed = NaN;
            end
        end

        function state = maxThrustState(assy, bc, v, esc, args)
        % powerState at the most total thrust the propulsion system can
        % deliver at one airspeed. Starts from the highest thrust any RPM
        % block gives at v (after installed losses), then lowers it as in
        % feasibleState if that isn't reachable.
        % -----------------------------------------------------------------
        % Arguments: same as powerState, without TReq
        % Returns the same struct as feasibleState
        % -----------------------------------------------------------------
            arguments
                assy (1,1) MotorPropAssy
                bc (1,1) string
                v (1,1) double
                esc (1,1) ESC
                args.numMotors (1,1) double = 2
                args.thrustLossFraction (1,1) double = 0
            end

            bcData = assy.perfData.(bc);
            fields = string(fieldnames(bcData));
            blockNames = fields(startsWith(fields, "RPM") & fields ~= "RPMmax");
            TBlock = nan(size(blockNames));
            for k = 1:numel(blockNames)
                blk = bcData.(blockNames(k));
                TBlock(k) = interp1(blk.v, blk.T, v);
            end
            TStart = max(TBlock) * args.numMotors * (1 - args.thrustLossFraction);
            state = PerformanceUtils.feasibleState(assy, bc, v, TStart, esc, numMotors = args.numMotors, thrustLossFraction = args.thrustLossFraction);
        end

        function printPowerState(state, motor, esc, battery)
        % Prints RPM, throttle, battery power and battery current of a
        % powerState / feasibleState struct, plus a note if the thrust had
        % to be lowered, and a warning for each of the motor, ESC and battery
        % current ratings it goes over. The battery check is propulsion
        % current only, section 7 of simulateConfiguration.m adds the controls
        % -----------------------------------------------------------------
            arguments
                state (1,1) struct
                motor (1,1) Motor
                esc (1,1) ESC
                battery (1,1) Battery
            end

            if ~state.feasible
                fprintf("\tPower state infeasible at this thrust/speed\n");
                return;
            end
            fprintf("\tRPM = %.0f\n\tThrottle = %.1f %%\n", state.RPM, state.throttle * 100);
            if isfield(state, "calibrated") && state.calibrated
                fprintf("\tBattery power = %.1f W (calibrated, motor + ESC losses %.1f W)\n", state.PBattery, state.PLossMotors + state.PLossESC);
            else
                fprintf("\tBattery power = %.1f W (losses: motors %.1f W, ESC %.1f W)\n", state.PBattery, state.PLossMotors, state.PLossESC);
            end
            fprintf("\tBattery current = %.2f A\n", state.IBattery);
            if isfield(state, "TUsed") && abs(state.TUsed - state.TReq) > 1e-9 * abs(state.TReq)
                fprintf("\tThrust changed from %.3f to %.3f lbf, the nearest the propulsion system can deliver\n", ...
                    state.TReq / PerformanceUtils.N_per_lbf, state.TUsed / PerformanceUtils.N_per_lbf);
            end
            % IMotor is per motor (one ESC each), IBattery is the total
            if state.IMotor > motor.I_max
                fprintf("\tWARNING: motor current %.1f A is over the motor's %.1f A rating\n", state.IMotor, motor.I_max);
            end
            if state.IMotor > esc.Icont
                fprintf("\tWARNING: motor current %.1f A is over the ESC's %.1f A rating\n", state.IMotor, esc.Icont);
            end
            if state.IBattery > battery.IMaxContinuous
                fprintf("\tWARNING: battery current %.1f A is over the battery's %.1f A continuous rating\n", state.IBattery, battery.IMaxContinuous);
            end
        end

        function excess = excessThrustPower(available, req)
        % Excess thrust and power (available minus required). Negative
        % values are set to 0 for visualization convenience in surf plots.
        % available and req must come from the same speed array.
        % Returns struct with fields T (N) and P (W)
        % -----------------------------------------------------------------
            T = available.T - req.TR;
            T(T < 0) = 0;
            P = available.PA - req.PR;
            P(P < 0) = 0;
            excess = struct("T", T, "P", P);
        end

        function plotExcess(weightCases, args)
        % Surface plots of excess thrust and excess power vs speed and RPM.
        % One figure each for thrust and power, all weightCases overlaid.
        % -----------------------------------------------------------------
        % Arguments
        %   weightCases = struct array with fields name, available, excess (as built
        %       from thrustPowerAvailable and excessThrustPower)
        %   speedUnit = "m/s" (default) or "ft/s" for the speed axis
        % -----------------------------------------------------------------
            arguments
                weightCases struct
                args.speedUnit (1,1) string {mustBeMember(args.speedUnit, ["m/s", "ft/s"])} = "m/s"
            end

            if args.speedUnit == "ft/s"
                vScale = PerformanceUtils.ft_per_m;
            else
                vScale = 1;
            end
            multiple = numel(weightCases) > 1;
            colors = lines(numel(weightCases));

            figTSurf = figure();
            axTSurf = axes(figTSurf);
            figPSurf = figure();
            axPSurf = axes(figPSurf);
            for ax = [axTSurf, axPSurf]
                grid(ax, "on");
                hold(ax, "on");
                view(ax, 3);
                xlabel(ax, "v, " + args.speedUnit);
                ylabel(ax, "RPM");
            end
            zlabel(axTSurf, "TA - TR, N");
            title(axTSurf, "Excess Thrust vs RPM, v");
            zlabel(axPSurf, "PA - PR, W");
            title(axPSurf, "Excess Power vs RPM, v");

            for c = 1:numel(weightCases)
                valid = weightCases(c).available.valid;
                if ~any(valid)
                    continue;
                end
                vPlot = weightCases(c).available.v(:, valid) * vScale;
                RPMMesh = repmat(weightCases(c).available.RPM(valid), size(vPlot, 1), 1);
                sT = surf(axTSurf, vPlot, RPMMesh, weightCases(c).excess.T(:, valid), "DisplayName", weightCases(c).name);
                sP = surf(axPSurf, vPlot, RPMMesh, weightCases(c).excess.P(:, valid), "DisplayName", weightCases(c).name);
                if multiple
                    set([sT, sP], "FaceColor", colors(c, :), "FaceAlpha", 0.6);
                end
            end
            if multiple
                legend(axTSurf, "show");
                legend(axPSurf, "show");
            end
        end

        function plotv_nDiagram(vData, nData)
            figv_nDiagram = figure();
            axv_nDiagram = axes(figv_nDiagram);
            plot(axv_nDiagram)
        end
    end
end