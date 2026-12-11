% Stores simulated full wing-body aerodynamic data.
% Pass it a config name (or an array of names) and it reads that config
% from config/wingBodyConfigs.txt, returning the object(s)
% -------------------------------------------------------------------------
% Dependencies
%   1) config/wingBodyConfigs.txt
%   2) GetConfigData.m
%   3) data/simulated/wingBody/: the sim's coefficient spreadsheet
% -------------------------------------------------------------------------
% Assumptions
%   1) The coeffs spreadsheet has at least the columns alpha (deg), CL,
%       CD0 and CD, all the same length. alpha is body-referenced
% -------------------------------------------------------------------------
% Comments
%   1) Vectorized. Pass in configName as an array and a same-sized array
%       of objects is returned
%   2) CD in the table is CD0 + CDiSurface. It doesn't include CDiWake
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
classdef WingBody

    properties (Constant)
        configFile = "wingBodyConfigs.txt";
        requiredCoeffFields = ["alpha", "CL", "CD0", "CD"];
    end

    properties (SetAccess = private)
        name % the sim config name
        tool % simulation tool, string
        Re % Reynolds number of the sim, numeric
        xcg % CG location used by the sim, numeric (m)
        elevonState % "trimmed", "untrimmed" or "unknown", string
        CLmax2d % 2D max lift coefficient used in the sim's stall model
        Cl02d % 2D lift coefficient at zero AoA used in the sim's stall model
        coeffs struct % tabulated coefficients vs AoA, struct (alpha field has units of degrees)
    end

    methods (Access = public)

        % Constructor
        function obj = WingBody(configName)
            % If no arguments were passed, just return empty WingBody object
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

            configFile = WingBody.configFile;

            data = GetConfigData(configFile = configFile, configName = configName);

            % If numConfigNames is not 1, flag there as being multiple and
            % preallocate array of obj types for speed's sake
            numConfigNames = numel(configName);
            flagMultipleConfigNames = false;
            if numConfigNames ~= 1
                flagMultipleConfigNames = true;
                obj(numConfigNames) = WingBody();
            end

            for i = 1:numConfigNames
                thisConfigName = configName(i);

                obj(i).name = thisConfigName;
                obj(i).tool = string(data(i).tool);
                obj(i).Re = data(i).Re;
                obj(i).xcg = data(i).xcg;
                obj(i).elevonState = string(data(i).elevonState);
                obj(i).CLmax2d = data(i).CLmax2d;
                obj(i).Cl02d = data(i).Cl02d;

                % coeffs must be a struct built from the tabulated values
                % spreadsheet, with a field for each column
                if ~isstruct(data(i).coeffs)
                    error("Invalid value ""%s"" set to coeffs variable for ""%s"" config in ""%s"", it must be the name of a .xlsx file", string(data(i).coeffs), thisConfigName, configFile);
                end
                missingFields = setdiff(WingBody.requiredCoeffFields, string(fieldnames(data(i).coeffs)));
                if ~isempty(missingFields)
                    error("coeffs table for ""%s"" config in ""%s"" is missing column(s): %s", thisConfigName, configFile, strjoin(missingFields, ", "));
                end
                obj(i).coeffs = data(i).coeffs;
            end

            % Make sure array of obj type is same size as configName, if
            % it's not 1
            if flagMultipleConfigNames
                obj = reshape(obj, size(configName));
            end

            return;
        end

        function disp(obj)
            fprintf("Wing-body ""%s""\n" + ...
                    "\ttool = %s\n" + ...
                    "\tRe = %g\n" + ...
                    "\txcg = %.6f m\n" + ...
                    "\televonState = %s\n" + ...
                    "\tCLmax2d = %.3f\n" + ...
                    "\tCl02d = %.3f\n" + ...
                    "\ttable CLmax = %.4f at alpha = %.2f deg\n", ...
                    obj.name, obj.tool, obj.Re, obj.xcg, obj.elevonState, obj.CLmax2d, obj.Cl02d, ...
                    max(obj.coeffs.CL), obj.coeffs.alpha(find(obj.coeffs.CL == max(obj.coeffs.CL), 1)));
        end
    end
end
