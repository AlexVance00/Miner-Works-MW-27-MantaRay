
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
% -------------------------------------------------------------------------
% Document Version 1.0, earlier versions:
%   - <Version>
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

    methods (Access = public)

        % Constructor
        function obj = Servo(configName)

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
            end

            % Make sure array of obj type is same size as configName, if
            % it's not 1
            if flagMultipleConfigNames
                obj = reshape(obj, size(configName));
            end

            return;
        end
    end

    methods (Access = private)

    end
end
