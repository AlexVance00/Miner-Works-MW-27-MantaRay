% Stores receiver data.
% Pass it a config name (or an array of names) and it reads that config
% from config/receiverConfigs.txt, returning the object(s)
% -------------------------------------------------------------------------
% Dependencies
%   1) config/receiverConfigs.txt
%   2) GetConfigData.m
% -------------------------------------------------------------------------
% Assumptions
%   1) I_operating is the nominal current the receiver draws from the
%       BEC while powered, constant in flight
% -------------------------------------------------------------------------
% Comments
%   1) Vectorized. Pass in configName as an array and a same-sized array
%       of objects is returned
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
classdef Receiver

    properties (Constant)
        configFile = "receiverConfigs.txt";
    end

    properties (SetAccess = private)
        name % the receiver name/classification
        W % weight, numeric (kg)
        I_operating % nominal operating current, numeric (A)
        V_min = NaN % min operating voltage (V), optional
        V_max = NaN % max operating voltage (V), optional
    end

    methods (Access = public)

        % Constructor
        function obj = Receiver(configName)
            % If no arguments were passed, just return empty Receiver object
            if nargin == 0
                return;
            end

            % Check if configName was correctly passed as string
            if ~isstring(configName)
                % Check if it was a char instead
                if ~ischar(configName)
                    error("Passed ""%s"" argument must be string or char types, but was passed as %s", configName, class(configName));
                else
                    configName = string(configName);
                end
            end

            configFile = Receiver.configFile;

            data = GetConfigData(configFile = configFile, configName = configName);

            % If numConfigNames is not 1, flag there as being multiple and
            % preallocate array of obj types for speed's sake
            numConfigNames = numel(configName);
            flagMultipleConfigNames = false;
            if numConfigNames ~= 1
                flagMultipleConfigNames = true;
                obj(numConfigNames) = Receiver();
            end

            for i = 1:numConfigNames
                obj(i).name = configName(i);
                obj(i).W = data(i).W;
                obj(i).I_operating = data(i).I_operating;
                for f = ["V_min", "V_max"]
                    if isfield(data(i), f) && ~isempty(data(i).(f))
                        obj(i).(f) = data(i).(f);
                    end
                end
            end

            % Make sure array of obj type is same size as configName, if
            % it's not 1
            if flagMultipleConfigNames
                obj = reshape(obj, size(configName));
            end

            return;
        end

        function disp(obj)
            for i = 1:numel(obj)
                fprintf("Receiver ""%s""\n" + ...
                        "\tW = %.4f kg\n" + ...
                        "\tI_operating = %.3f A\n" + ...
                        "\toperating voltage = %.1f to %.1f V\n", obj(i).name, obj(i).W, obj(i).I_operating, obj(i).V_min, obj(i).V_max);
            end
        end
    end
end
