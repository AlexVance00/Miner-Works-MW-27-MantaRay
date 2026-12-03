% Library of performance analysis methods
% -------------------------------------------------------------------------
% Dependencies
%   1) MotorPropAssy.m Version 1.0
%   2) ESC.m Version 1.0
% -------------------------------------------------------------------------
% Comments
%   1) All methods use SI units (m/s, N, W, A, V) unless stated otherwise.
%       Convert from ft/s, lbf, etc. at the call site.
% -------------------------------------------------------------------------
classdef PerformanceUtils
    properties (Constant)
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
        %   withinCurrentLimits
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
                "withinCurrentLimits", false);

            bcData = assy.perfData.(bc);
            fields = string(fieldnames(bcData));
            blockNames = fields(startsWith(fields, "RPM") & fields ~= "RPMmax");
            RPMs = str2double(erase(blockNames, "RPM"));
            [RPMs, order] = sort(RPMs);
            blockNames = blockNames(order);

            % Thrust and shaft power each RPM block gives at this speed
            TBlock = nan(size(RPMs));
            PBlock = nan(size(RPMs));
            for k = 1:numel(RPMs)
                blk = bcData.(blockNames(k));
                TBlock(k) = interp1(blk.v, blk.T, v);
                PBlock(k) = interp1(blk.v, blk.P, v);
            end
            valid = ~isnan(TBlock) & ~isnan(PBlock);

            % Required prop thrust per motor, before losses
            TPerMotor = TReq / args.numMotors / (1 - args.thrustLossFraction);

            % Need at least 2 blocks to interpolate, and TPerMotor inside range
            if nnz(valid) < 2 || TPerMotor < min(TBlock(valid)) || TPerMotor > max(TBlock(valid))
                return;
            end

            RPM = interp1(TBlock(valid), RPMs(valid), TPerMotor);
            PShaftPerMotor = interp1(RPMs(valid), PBlock(valid), RPM);

            % Motor model, same as flightEnvelopeSizer's cruise block
            motor = assy.motor;
            EMF = RPM / motor.kv;
            IMotor = PShaftPerMotor / EMF + motor.I_o;
            VMotor = EMF + IMotor * motor.R;
            throttle = VMotor / bcData.V;
            PElecMotors = args.numMotors * VMotor * IMotor;
            PBattery = PElecMotors / esc.eta;

            state.RPM = RPM;
            state.PShaft = PShaftPerMotor * args.numMotors;
            state.IMotor = IMotor;
            state.VMotor = VMotor;
            state.throttle = throttle;
            state.PElecMotors = PElecMotors;
            state.PBattery = PBattery;
            state.IBattery = PBattery / bcData.V;
            state.withinCurrentLimits = IMotor <= motor.I_max && IMotor <= esc.Icont;
            state.feasible = throttle <= 1;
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

        function plotv_nDiagram(vData, nData)
            figv_nDiagram = figure();
            axv_nDiagram = axes(figv_nDiagram);
            plot(axv_nDiagram)
        end
    end
end