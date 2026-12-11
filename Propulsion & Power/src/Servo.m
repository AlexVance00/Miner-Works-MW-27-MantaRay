% Stores servo data.
% Pass it a config name (or an array of names) and it reads that config
% from config/servoConfigs.txt, returning the object(s)
% -------------------------------------------------------------------------
% Dependencies
%   1) config/servoConfigs.txt
%   2) GetConfigData.m
% -------------------------------------------------------------------------
% Assumptions
%   1) Meant for hobby servos and the current specs on their listing pages
%   2) A servo draws stall current for its duty cycle and no-load current
%       the rest of the time
% -------------------------------------------------------------------------
% Comments
%   1) Vectorized. Pass in configName as an array and a same-sized array
%       of objects is returned
%   2) dutyCycle isn't part of the configs. Pass it as an optional second
%       argument (a scalar, or an array the same size as configName), or
%       set it on the object after creation. It defaults to 0
%   3) averageCurrent() and averagePower() give the average draw of each
%       servo at a supply voltage, from dutyCycle
%   4) Any of the four voltage-specific currents may be NaN in the config.
%       For each of stall and no-load current, averageCurrent() uses, in
%       order: both values (linear in voltage), whichever one is listed
%       (held constant), then the optional I_Stall_Est / I_NoLoad_Est
%       config values. If none exist it errors, naming the servo
%   5) Stall torque (kg-cm) is optional and listed at 4.8, 6 and 7.4 V.
%       stallTorque() gives it at any voltage. Nothing else uses it yet
% -------------------------------------------------------------------------
% Sources
%   None listed yet
% -------------------------------------------------------------------------
% Document Version 1.3, earlier versions:
%   - 1.2
%   - 1.1
%   - 1.0
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Adrien Hartman (adrienh01 on Github)
% -------------------------------------------------------------------------
classdef Servo

    properties (Constant)
        configFile = "servoConfigs.txt";
    end

    properties (SetAccess = private)
        name            % The servo name/classification
        W               % Weight, (kg)
        I_Stall_6V      % Stall load current at 6V, (A)
        I_Stall_7_4V    % Stall load current at 7.4V, (A)
        I_NoLoad_6V     % No load current at 6V, (A)
        I_NoLoad_7_4V   % No load current at 7.4V, (A)
        V_min           % Min operating voltage, (V)
        V_max           % Max operating voltage, (V)
        I_Stall_Est = NaN   % Stall load current to use when neither the 6V nor 7.4V value is listed, (A), optional
        I_NoLoad_Est = NaN  % No load current to use when neither the 6V nor 7.4V value is listed, (A), optional
        Torque_4_8V = NaN   % Stall torque at 4.8V, (kg-cm), optional
        Torque_6V = NaN     % Stall torque at 6V, (kg-cm), optional
        Torque_7_4V = NaN   % Stall torque at 7.4V, (kg-cm), optional
    end

    properties (Access = public)
        % Fraction of the time the servo is under load, 0 to 1. Not a
        % config value, set at construction or afterwards
        dutyCycle (1,1) double {mustBeNonnegative, mustBeLessThanOrEqual(dutyCycle, 1)} = 0
    end

    methods (Access = public)

        % Constructor
        function obj = Servo(configName, dutyCycle)

            % If no arguments were passed, just return empty object
            if nargin == 0
                return;
            end

            % Check if configName was correctly passed as string
            if ~isstring(configName)
                % Check if it was a char instead
                if ~ischar(configName)
                    % If not, it needs to be 1 or the other, so throw error
                    error("configName must be string or char types, but was passed as %s", class(configName));
                else
                    % If so, convert to string for ease later when using
                    % numel() and size()
                    configName = string(configName);
                end
            end

            % dutyCycle is optional, scalar or same size as configName
            if nargin < 2
                dutyCycle = 0;
            end
            if ~isscalar(dutyCycle) && ~isequal(size(dutyCycle), size(configName))
                error("dutyCycle must be a scalar or the same size as configName");
            end
            if isscalar(dutyCycle)
                dutyCycle = repmat(dutyCycle, size(configName));
            end

            configFile = Servo.configFile;

            % Can assume what data will be in there because we know what
            % will be in the hardcoded configFile variables list
            % Get number of config names passed- configName could be an
            % array, this is vectorized
            data = GetConfigData(configFile = configFile, configName = configName);

            % If numConfigNames is not 1, flag there as being multiple and
            % preallocate array of obj types for speed's sake
            numConfigNames = numel(configName);
            flagMultipleConfigNames = false;

            if numConfigNames ~= 1
                flagMultipleConfigNames = true;
                obj(numConfigNames) = Servo();
            end

            % Assign obj properties values from data's fields for each
            % config name passed
            for i = 1:numConfigNames
                thisConfigName = configName(i);

                % This is where the assumptions about each config's
                % variables is useful
                obj(i).name = thisConfigName;
                obj(i).W = data(i).W;
                obj(i).I_Stall_6V = data(i).I_Stall_6V;
                obj(i).I_Stall_7_4V = data(i).I_Stall_7_4V;
                obj(i).I_NoLoad_6V = data(i).I_NoLoad_6V;
                obj(i).I_NoLoad_7_4V = data(i).I_NoLoad_7_4V;
                obj(i).V_min = data(i).V_min;
                obj(i).V_max = data(i).V_max;
                % Optional config values, left NaN if not in the config
                if isfield(data(i), "I_Stall_Est") && ~isempty(data(i).I_Stall_Est)
                    obj(i).I_Stall_Est = data(i).I_Stall_Est;
                end
                if isfield(data(i), "I_NoLoad_Est") && ~isempty(data(i).I_NoLoad_Est)
                    obj(i).I_NoLoad_Est = data(i).I_NoLoad_Est;
                end
                for f = ["Torque_4_8V", "Torque_6V", "Torque_7_4V"]
                    if isfield(data(i), f) && ~isempty(data(i).(f))
                        obj(i).(f) = data(i).(f);
                    end
                end
                obj(i).dutyCycle = dutyCycle(i);
            end

            % Make sure array of obj type is same size as configName, if
            % it's not 1
            if flagMultipleConfigNames
                obj = reshape(obj, size(configName));
            end

            return;
        end

        function I = averageCurrent(obj, V)
        % Average current draw of each servo at supply voltage V, A (same
        % size as obj). Stall current while under load (dutyCycle of the
        % time, conservative), no-load current the rest. Both are linearly
        % interpolated between the 6 V and 7.4 V values
        % -----------------------------------------------------------------
            arguments
                obj Servo
                V (1,1) double
            end
            I = zeros(size(obj));
            for i = 1:numel(obj)
                s = obj(i);
                if V < s.V_min || V > s.V_max
                    error("Supply voltage %.2f V is outside the operating range %.2f to %.2f V of servo ""%s""", V, s.V_min, s.V_max, s.name);
                end
                [IStall, INoLoad] = s.loadCurrents(V);
                I(i) = (1 - s.dutyCycle) * INoLoad + s.dutyCycle * IStall;
            end
        end

        function [IStall, INoLoad] = loadCurrents(obj, V)
        % Stall and no-load current of one servo at supply voltage V, A
        % -----------------------------------------------------------------
            arguments
                obj (1,1) Servo
                V (1,1) double
            end
            IStall = Servo.currentAt(V, obj.I_Stall_6V, obj.I_Stall_7_4V, obj.I_Stall_Est, "stall", obj.name);
            INoLoad = Servo.currentAt(V, obj.I_NoLoad_6V, obj.I_NoLoad_7_4V, obj.I_NoLoad_Est, "no-load", obj.name);
        end

        function P = averagePower(obj, V)
        % Average power draw of each servo at supply voltage V, W (same
        % size as obj)
        % -----------------------------------------------------------------
            arguments
                obj Servo
                V (1,1) double
            end
            P = V .* obj.averageCurrent(V);
        end

        function T = stallTorque(obj, V)
        % Stall torque of each servo at supply voltage V, kg-cm (same size
        % as obj). Linear between the listed voltages, held at the nearest
        % listed value outside them, NaN if no torque is listed
        % -----------------------------------------------------------------
            arguments
                obj Servo
                V (1,1) double
            end
            T = nan(size(obj));
            Vs = [4.8, 6, 7.4];
            for i = 1:numel(obj)
                Ts = [obj(i).Torque_4_8V, obj(i).Torque_6V, obj(i).Torque_7_4V];
                listed = ~isnan(Ts);
                if nnz(listed) == 1
                    T(i) = Ts(listed);
                elseif nnz(listed) > 1
                    T(i) = interp1(Vs(listed), Ts(listed), min(max(V, min(Vs(listed))), max(Vs(listed))));
                end
            end
        end


        function disp(obj)
            for i = 1:numel(obj)
                fprintf("Servo ""%s""\n" + ...
                        "\tW = %.4f kg\n" + ...
                        "\tdutyCycle = %.2f\n" + ...
                        "\toperating voltage = %.1f to %.1f V\n" + ...
                        "\tstall torque = %.2f kg-cm at 4.8 V, %.2f at 6 V, %.2f at 7.4 V\n", obj(i).name, obj(i).W, obj(i).dutyCycle, obj(i).V_min, obj(i).V_max, obj(i).Torque_4_8V, obj(i).Torque_6V, obj(i).Torque_7_4V);
            end
        end
    end

    methods (Static, Access = private)

        function I = currentAt(V, I6, I74, IEst, label, servoName)
        % Current at supply voltage V, A, from whatever data the config has
        %   both 6 V and 7.4 V listed: linear in voltage
        %   only one listed: that value, held constant with voltage
        %   neither listed: the optional estimate from the config
        % Errors if there is nothing to go on
        % -----------------------------------------------------------------
            has6 = ~isnan(I6);
            has74 = ~isnan(I74);
            if has6 && has74
                I = I6 + (V - 6) / (7.4 - 6) * (I74 - I6);
            elseif has6
                I = I6;
            elseif has74
                I = I74;
            elseif ~isnan(IEst)
                I = IEst;
            else
                error("Servo ""%s"" has no %s current data. Fill in its 6V or 7.4V value, or add I_Stall_Est / I_NoLoad_Est, in %s", servoName, label, Servo.configFile);
            end
        end
    end
end