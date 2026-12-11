% Stores battery (power plant energy storage) data.
% Pass it a config name (or an array of names) and it reads that config
% from config/batteryConfigs.txt, returning the object(s)
% -------------------------------------------------------------------------
% Dependencies
%   1) config/batteryConfigs.txt
%   2) GetConfigData.m
% -------------------------------------------------------------------------
% Assumptions
%   1) V is the nominal pack voltage, used to turn capacity (mAh) into
%       energy (Wh)
%   2) CRate is the continuous discharge rating
% -------------------------------------------------------------------------
% Comments
%   1) Vectorized. Pass in configName as an array and a same-sized array
%       of objects is returned
%   2) Dependent properties give the energy, max continuous current and
%       max continuous power implied by capacity and C rating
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
classdef Battery

    properties (Constant)
        configFile = "batteryConfigs.txt";
    end

    properties (SetAccess = private)
        name % the battery name/classification
        W % weight, numeric (kg)
        capacity % capacity, numeric (mAh)
        CRate % max continuous discharge rate, numeric (1/hr)
        V % nominal pack voltage, numeric (V)
        cells % number of cells in series, numeric
    end

    properties (Dependent)
        energy % nominal energy, Wh
        IMaxContinuous % max continuous discharge current, A
        PMaxContinuous % max continuous discharge power at nominal voltage, W
    end

    methods
        function energy = get.energy(obj)
            energy = obj.capacity ./ 1000 .* obj.V;
        end

        function IMaxContinuous = get.IMaxContinuous(obj)
            IMaxContinuous = obj.CRate .* obj.capacity ./ 1000;
        end

        function PMaxContinuous = get.PMaxContinuous(obj)
            PMaxContinuous = obj.IMaxContinuous .* obj.V;
        end
    end

    methods (Access = public)

        % Constructor
        function obj = Battery(configName)
            % If no arguments were passed, just return empty Battery object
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

            configFile = Battery.configFile;

            data = GetConfigData(configFile = configFile, configName = configName);

            % If numConfigNames is not 1, flag there as being multiple and
            % preallocate array of obj types for speed's sake
            numConfigNames = numel(configName);
            flagMultipleConfigNames = false;
            if numConfigNames ~= 1
                flagMultipleConfigNames = true;
                obj(numConfigNames) = Battery();
            end

            for i = 1:numConfigNames
                obj(i).name = configName(i);
                obj(i).W = data(i).W;
                obj(i).capacity = data(i).capacity;
                obj(i).CRate = data(i).CRate;
                obj(i).V = data(i).V;
                obj(i).cells = data(i).cells;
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
                fprintf("Battery ""%s""\n" + ...
                        "\tW = %.4f kg\n" + ...
                        "\tcapacity = %.0f mAh (%.2f Wh)\n" + ...
                        "\tCRate = %.0f 1/hr (max continuous %.1f A, %.0f W)\n" + ...
                        "\tV = %.2f V (%d cells)\n", obj(i).name, obj(i).W, obj(i).capacity, obj(i).energy, obj(i).CRate, obj(i).IMaxContinuous, obj(i).PMaxContinuous, obj(i).V, obj(i).cells);
            end
        end
    end
end
