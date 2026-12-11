% Stores complicated data for configuration combining motor and propeller
% into one structure
% -------------------------------------------------------------------------
% Dependencies
%   1) Propeller.m Version 1.0
%   2) Motor.m Version 1.0
% -------------------------------------------------------------------------
% Assumptions
%   1) motorConfigName and propConfigName will be 2D and the same
%   length
% -------------------------------------------------------------------------
% Comments
%   1) perfData contains performance data resulting from combining the
%   motor with the propeller, and has 1 field per compatible battery
%   configuration the motor and propeller can run with. For example, if a
%   motor and prop can be used together either with a 3S power plant or a
%   4S one, perfData will have a "Battery3S" field and a "Battery4S" field
%   2) If both are mx1, that's fine, and if motorConfigName is mx1 and
%   propConfigName is 1xm, that's also fine. The returned array will be the
%   same size as motorConfigName, mx1 in this example
% -------------------------------------------------------------------------
% Document Version 1.0, earlier versions:
%   - <Version>
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github)
classdef MotorPropAssy

    properties (Constant)
        LiPoBatteryVnom = 3.7; % nominal LiPo battery voltage for 1S battery
    end

    properties (SetAccess = private)
        motor Motor
        propeller Propeller
        perfData = struct() % performance data struct with fields:
            % RPMmax:  max RPM of assy
            % nmax:    max revs/s of assy
            % v:    Speed array, m/s
            % V:    Voltage, V
            % T:    Thrust array, N
            % P:    Power array, W
        W % weight kg
    end

    methods (Access = public)

        % Constructor
        function obj = MotorPropAssy(motorConfigName, propConfigName)
            % If not enough arguments were passed, just return empty
            % objects
            if nargin == 0
                return;
            end
            % If only 1 was passed, it must have been the first mandatory
            % argument, so generate 1 MotorPropAssy for each
            % motorConfigName passed
            if nargin == 1
                % If numMotors is not 1, flag there as being multiple and
                % preallocate array of obj types for speed's sake
                numMotors = numel(motorConfigName);
                flagMultipleMotors = false;
                if numMotors ~= 1
                    flagMultipleMotors = true;
                    obj(numMotors) = MotorPropAssy();
                end
                for m = 1:numMotors
                    obj(m).motor = Motor(motorConfigName(m));
                end
                % Make sure array of obj type is same size as motorConfigName, if
                % it's not 1
                if flagMultipleMotors
                    obj = reshape(obj, size(motorConfigName));
                end
                return;
            end
            % Check if args are the right size
            if ~isvector(motorConfigName)
                error("motorConfigName was not passed in as vector\n");
            elseif ~isvector(propConfigName)
                error("propConfigName was not passed in as vector\n");
            end

            numMotors = numel(motorConfigName);
            numProps = numel(propConfigName);
            % Check if sizes are equal
            if numMotors ~= numProps
                error("Number of motors, %d, needs to equal number of propellers, %d\n", numMotors, numProps);
            end
            
            % Below is the normal case, both arguments were passed. Return
            % a MotorPropAssy for each combination of motor and propeller
            flagMultipleAssys = false;
            if numMotors ~= 1
                flagMultipleAssys = true;
                obj(numMotors) = MotorPropAssy();
            end

            for m = 1:numMotors
                obj(m).motor = Motor(motorConfigName(m));
                obj(m).propeller = Propeller(propConfigName(m));
                obj(m).W = obj(m).motor.W + obj(m).propeller.W;

                % Get which row numbers in motor's data table this
                % propeller lives. It could be more than 1. If it's 0,
                % throw warning and set perfData to missing
                rowNumber = find(obj(m).motor.perfData.propSize == obj(m).propeller.size);
                if isempty(rowNumber)
                    % 0 matches case
                    warning("No data for propeller %s with motor %s", propConfigName(m), motorConfigName(m));
                    obj(m).perfData = missing;
                    continue;
                elseif isscalar(rowNumber)
                    % 1 match case
                    % Check colorRating. If it's not green, this isn't a
                    % usable case
                    colorRating = obj(m).motor.perfData.colorRating(rowNumber);
                    if colorRating ~= "g"
                        warning("Propeller %s incompatible with motor %s, color rating is %s", propConfigName(m), motorConfigName(m), colorRating);
                        obj(m).perfData = missing;
                        continue;
                    end
                    Scount = string(round(obj(m).motor.perfData.V(rowNumber) / MotorPropAssy.LiPoBatteryVnom));
                    obj(m).perfData.("Battery" + Scount + "S").RPMmax = obj(m).motor.perfData.RPM(rowNumber);
                    obj(m).perfData.("Battery" + Scount + "S").nmax = obj(m).perfData.("Battery" + Scount + "S").RPMmax / 60; % n is rev/s, used in calculating other params
                    % Estimate nominal voltage
                    obj(m).perfData.("Battery" + Scount + "S").V = str2double(Scount) * MotorPropAssy.LiPoBatteryVnom;
                    obj(m).perfData.("Battery" + Scount + "S").bench = MotorPropAssy.benchPoint(obj(m).motor, rowNumber);
                    obj(m).perfData.("Battery" + Scount + "S") = MotorPropAssy.addPropBlocks( ...
                        obj(m).perfData.("Battery" + Scount + "S"), obj(m).propeller);
                else
                    % >1 matches case
                    for r = 1:numel(rowNumber)
                        thisRowNumber = rowNumber(r);
                        Scount = string(round(obj(m).motor.perfData.V(thisRowNumber) / MotorPropAssy.LiPoBatteryVnom));
                        % Check colorRating. If it's not green, this isn't a
                        % usable case
                        colorRating = obj(m).motor.perfData.colorRating(thisRowNumber);
                        if colorRating ~= "g"
                            warning("Propeller %s incompatible with motor %s for %sS battery config., color rating is %s", propConfigName(m), motorConfigName(m), Scount, colorRating);
                            continue;
                        end
                        obj(m).perfData.("Battery" + Scount + "S").RPMmax = obj(m).motor.perfData.RPM(thisRowNumber);
                        obj(m).perfData.("Battery" + Scount + "S").nmax = obj(m).perfData.("Battery" + Scount + "S").RPMmax / 60; % n is rev/s, used in calculating other params
                        % Estimate nominal voltage
                        obj(m).perfData.("Battery" + Scount + "S").V = str2double(Scount) * MotorPropAssy.LiPoBatteryVnom;
                        obj(m).perfData.("Battery" + Scount + "S").bench = MotorPropAssy.benchPoint(obj(m).motor, thisRowNumber);
                        obj(m).perfData.("Battery" + Scount + "S") = MotorPropAssy.addPropBlocks( ...
                            obj(m).perfData.("Battery" + Scount + "S"), obj(m).propeller);
                    end
                end
            end

            obj = reshape(obj, size(motorConfigName));

            return;
        end

        function obj = calibratePowertrain(obj)
        % Calibrates the whole chain from the ESC input to the prop, not just
        % the motor: fits an effective resistance and no-load current to the
        % motor's bench test with this prop, for each battery config. With them, the
        % motor model plus the prop data give the tested voltage and current
        % at the tested RPM:
        %   REff  = (Vbench - RPMbench / kv) / Ibench
        %   IoEff = Ibench - Pprop / (RPMbench / kv)
        % where Pprop is the prop's static shaft power at RPMbench. The test
        % is taken to be measured at the ESC input, so the ESC's losses are
        % inside the fit and no separate ESC efficiency applies (etaESC = 1).
        % REff and IoEff are not motor properties. They lump together ESC,
        % motor and any wiring losses, and any error in the prop data
        % -----------------------------------------------------------------
            configs = string(fieldnames(obj.perfData));
            for k = 1:numel(configs)
                data = obj.perfData.(configs(k));
                topName = "RPM" + sprintf("%d", round(data.bench.RPM));
                if ~isfield(data, topName)
                    error("Can't calibrate %s: prop data doesn't reach the tested %.0f RPM", configs(k), data.bench.RPM);
                end
                Pprop = interp1(data.(topName).v, data.(topName).P, 0);
                EMF = data.bench.RPM / obj.motor.kv;
                REff = (data.bench.V - EMF) / data.bench.I;
                IoEff = data.bench.I - Pprop / EMF;
                if ~(REff > 0 && IoEff >= 0)
                    error("Can't calibrate %s: fit gave R = %.4f ohm, Io = %.2f A, so the bench test and prop data disagree too much", configs(k), REff, IoEff);
                end
                obj.perfData.(configs(k)).calibration = struct("REff", REff, "IoEff", IoEff, "etaESC", 1, "Pprop", Pprop);
            end
        end

        function disp(motorPropAssy)
            fprintf("motorPropAssy for motor ""%s"" and propeller ""%s""\n" + ...
                    "\tLiPoBatteryVnom = %.2f V\n" + ...
                    "\tW (net weight) = %.3f kg\n" + ...
                    "\tValid Battery Configs.:\n", motorPropAssy.motor.name, motorPropAssy.propeller.name, motorPropAssy.LiPoBatteryVnom, motorPropAssy.W);
            disp(fields(motorPropAssy.perfData));
            disp(motorPropAssy.motor);
            disp(motorPropAssy.propeller);
        end
    end

    methods (Static, Access = private)

        function data = addPropBlocks(data, propeller)
        % Adds the prop's RPM blocks to one battery config's data, up to
        % exactly data.RPMmax. If RPMmax falls between two of the prop's
        % blocks, the top block is interpolated between them, row by row
        % (the same fraction of each block's speed range). If RPMmax is
        % above the prop's highest block, the data stops at that block
        % -----------------------------------------------------------------
            names = string(fieldnames(propeller.perfData));
            RPMs = str2double(erase(names, "RPM"));
            [RPMs, order] = sort(RPMs);
            names = names(order);

            for b = find(RPMs <= data.RPMmax)'
                data.(names(b)) = MotorPropAssy.readBlock(propeller.perfData.(names(b)));
            end

            iLo = find(RPMs <= data.RPMmax, 1, "last");
            iHi = find(RPMs > data.RPMmax, 1, "first");
            if isempty(iHi) || (~isempty(iLo) && RPMs(iLo) == data.RPMmax)
                return;
            end
            if isempty(iLo)
                error("RPMmax %.0f is below the lowest RPM block of propeller %s", data.RPMmax, propeller.name);
            end

            lo = MotorPropAssy.readBlock(propeller.perfData.(names(iLo)));
            hi = MotorPropAssy.readBlock(propeller.perfData.(names(iHi)));
            frac = (data.RPMmax - RPMs(iLo)) / (RPMs(iHi) - RPMs(iLo));
            rows = linspace(0, 1, numel(lo.v))';
            rowsHi = linspace(0, 1, numel(hi.v))';
            top = struct();
            for field = ["v", "T", "P", "Pe"]
                hiOnRows = interp1(rowsHi, hi.(field), rows);
                top.(field) = lo.(field) + frac .* (hiOnRows - lo.(field));
            end
            data.("RPM" + sprintf("%d", round(data.RPMmax))) = top;
            % Which blocks the top one came from, for the calculation trace
            data.topBlock = struct("RPMLo", RPMs(iLo), "RPMHi", RPMs(iHi), "frac", frac);
        end

        function bench = benchPoint(motor, row)
        % The motor's bench test with one prop: voltage, current and RPM
            bench = struct("V", motor.perfData.V(row), "I", motor.perfData.I(row), "RPM", motor.perfData.RPM(row));
        end

        function block = readBlock(blockData)
        % Speed, thrust, shaft power and efficiency from one RPM block of
        % the propeller's data
            block.v = [blockData{3:end, 1}]' ./ 2.237; % mph to m/s
            block.T = [blockData{3:end, 11}]'; % N
            block.P = [blockData{3:end, 9}]'; % W
            block.Pe = [blockData{3:end, 16}]'; % no units, propeller efficiency
        end
    end
end