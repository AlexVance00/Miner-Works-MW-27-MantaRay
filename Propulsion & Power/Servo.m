% Stores servo data. Initialized with a configName input, which it uses
% to search the configFile for what data to pull.
% -------------------------------------------------------------------------
% Dependencies
%   1) servo.txt
%   2) GetConfigData.m Version 2.1
% -------------------------------------------------------------------------
% Assumptions
%   1) Meant to be used with servo motors and their performance data
%       listing pages
% -------------------------------------------------------------------------
% Comments
%   1) Vectorized. Pass in configName as an array and a same-sized array of
%       Servo objects will be returned
%   2) dutyCycle isn't part of the configs. Pass it as an optional second
%       argument (a scalar, or an array the same size as configName), or set
%       it on the object after creation. It defaults to 0
%   3) averageCurrent() and averagePower() give the average draw of each
%       servo at a supply voltage, from dutyCycle
% -------------------------------------------------------------------------
% Document Version 1.1, earlier versions:
%   - 1.0
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Adrien Hartman

classdef Servo

    properties (Constant)
        configFile = "servo.txt";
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
                frac = (V - 6) / (7.4 - 6);
                IStall = s.I_Stall_6V + frac * (s.I_Stall_7_4V - s.I_Stall_6V);
                INoLoad = s.I_NoLoad_6V + frac * (s.I_NoLoad_7_4V - s.I_NoLoad_6V);
                I(i) = (1 - s.dutyCycle) * INoLoad + s.dutyCycle * IStall;
            end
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

        function disp(obj)
            for i = 1:numel(obj)
                fprintf("Servo ""%s""\n" + ...
                        "\tW = %.4f kg\n" + ...
                        "\tdutyCycle = %.2f\n" + ...
                        "\toperating voltage = %.1f to %.1f V\n", obj(i).name, obj(i).W, obj(i).dutyCycle, obj(i).V_min, obj(i).V_max);
            end
        end
    end

    methods (Access = private)

    end
end