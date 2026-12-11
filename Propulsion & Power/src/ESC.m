% Stores ESC (electronic speed controller) data.
% Pass it a config name (or an array of names) and it reads that config
% from config/ESCConfigs.txt, returning the object(s)
% -------------------------------------------------------------------------
% Dependencies
%   1) config/ESCConfigs.txt
%   2) GetConfigData.m
% -------------------------------------------------------------------------
% Assumptions
%   1) eta (ESC efficiency) is an estimate. It's only used when the
%       powertrain isn't calibrated to a bench test
%   2) VBEC is the voltage the ESC's BEC supplies to the receiver and servos
% -------------------------------------------------------------------------
% Comments
%   1) Vectorized. Pass in configName as an array and a same-sized array
%       of objects is returned
%   2) Icont is the continuous current rating, used to warn when a
%       power state needs more
%   3) IBEC is the BEC's continuous current rating, used to check the
%       receiver and servo load. Optional, NaN if not listed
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
classdef ESC

    properties (Constant)
        configFile = "ESCConfigs.txt";
        % Estimation of efficiency, based on this paper. Rough,
        % conservative estimate. ~18A 920KV 3S battery/motor config,
        % ~10kRPM at no load, across various throttles, 82-94% ESC
        % efficiency
        % https://drum.lib.umd.edu/items/99aa1e18-8a78-4029-a7c8-6bf2b5f18d6c
        eta = 0.82;
    end

    properties (SetAccess = private)
        name % the motor name/classification
        Icont % continuous current (A)
        W % weight (kg)
        type % "brushless" or "brushed"
        VBEC % BEC (battery elimination circuit) voltage (V)
        IBEC = NaN % BEC continuous current rating (A), optional
    end

    methods (Access = public)

        % Constructor
        function obj = ESC(configName)
            % If no arguments were passed, just return empty object
            if nargin == 0
                return;
            end

            % Check if configName was correctly passed as string
            if ~isstring(configName)
                % Check if it was a char instead
                if ~ischar(configName)
                    % If not, it needs to be 1 or the other, so throw error
                    error("Passed ""%s"" argument must be string or char types, but was passed as %s", configName, class(configName));
                else
                    % If so, convert to string for ease later when using
                    % numel() and size()
                    configName = string(configName); % Useful for later when numel() and size() are used
                end
            end

            configFile = ESC.configFile;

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
                obj(numConfigNames) = ESC();
            end

            % Assign obj properties values from data's fields for each
            % config name passed
            for i = 1:numConfigNames
                thisConfigName = configName(i);

                % This is where the assumptions about each config's
                % variables is useful
                obj(i).name = thisConfigName;
                obj(i).Icont = data(i).Icont;
                obj(i).W = data(i).W;
                obj(i).type = data(i).type;
                obj(i).VBEC = data(i).VBEC;
                if isfield(data(i), "IBEC") && ~isempty(data(i).IBEC)
                    obj(i).IBEC = data(i).IBEC;
                end
            end

            % Make sure array of obj type is same size as configName, if
            % it's not 1
            if flagMultipleConfigNames
                obj = reshape(obj, size(configName));
            end

            return;
        end

        function disp(esc)
            fprintf("ESC ""%s""\n" + ...
                    "\tIcont = %.1f A\n" + ...
                    "\tW = %.3f kg\n" + ...
                    "\tVBEC = %.1f V\n" + ...
                    "\tIBEC = %.1f A\n", esc.name, esc.Icont, esc.W, esc.VBEC, esc.IBEC);
        end
    end

    methods (Access = private)

    end
end