% Stores 2D airfoil data.
% Pass it a config name (or an array of names) and it reads that config
% from config/airfoilConfigs.txt, returning the object(s)
% -------------------------------------------------------------------------
% Dependencies
%   1) config/airfoilConfigs.txt
%   2) GetConfigData.m
%   3) data/simulated/airfoil/: one spreadsheet per airfoil, named in
%       the config's polar line
% -------------------------------------------------------------------------
% Assumptions
%   1) Each airfoil's c_d and c_l are given at the same angles of attack,
%       in one spreadsheet with columns alpha (deg), c_d and c_l
% -------------------------------------------------------------------------
% Comments
%   1) Vectorized. Pass in configName as an array and a same-sized array
%       of objects is returned
%   2) If the spreadsheet has no c_l column, c_l is computed from the
%       thin-airfoil line c_l = a0 * (alpha - alpha_L0)
%   3) Angles are stored in degrees
% -------------------------------------------------------------------------
% Sources
%   None listed yet
% -------------------------------------------------------------------------
% Document Version 3.0, earlier versions:
%   - 2.0
%   - 1.0
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github), partially with Claude
% Opus 5.5 (Medium)
% -------------------------------------------------------------------------
classdef Airfoil

    properties (Constant)
        configFile = "airfoilConfigs.txt";
    end

    properties (SetAccess = private)
        name % the airfoil name/classification
        a0 % 2D lift curve slope, string (degrees^-1)
        alpha_L0 % zero lift angle of attack, numeric (degrees)
        c_d struct % 2D drag coefficient curve vs AoA, struct (alpha field has units of degrees)
        c_l struct % 2D lift coefficient curve vs AOA, struct (alpha field has units of degrees)
    end

    methods (Access = public)

        % Constructor
        function obj = Airfoil(configName)
            % If no arguments were passed, just return empty Airfoil object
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
                    configName = string(configName);
                end
            end

            configFile = Airfoil.configFile;
            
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
                obj(numConfigNames) = Airfoil();
            end

            % Assign obj properties values from data's fields for each
            % config name passed
            for i = 1:numConfigNames
                thisConfigName = configName(i);

                % This is where the assumptions about each config's
                % variables is useful
                obj(i).name = thisConfigName;
                obj(i).a0 = data(i).a0;
                obj(i).alpha_L0 = data(i).alpha_L0;

                % One spreadsheet per airfoil, with columns alpha (deg), c_d,
                % and c_l. If it has no c_l column, c_l comes from Getc_l()
                polar = data(i).polar;
                if ~isstruct(polar) || ~all(isfield(polar, ["alpha", "c_d"]))
                    error("polar for ""%s"" config in ""%s"" must be a .xlsx file with alpha and c_d columns", thisConfigName, configFile);
                end
                obj(i).c_d = struct("alpha", polar.alpha, "c_d", polar.c_d);
                if isfield(polar, "c_l")
                    obj(i).c_l = struct("alpha", polar.alpha, "c_l", polar.c_l);
                else
                    obj(i).c_l = struct("alpha", polar.alpha, "c_l", obj(i).Getc_l(polar.alpha));
                end

            end

            % Make sure array of obj type is same size as configName, if
            % it's not 1
            if flagMultipleConfigNames
                obj = reshape(obj, size(configName));
            end

            return;
        end

        function disp(airfoil)
            cl_max = max(airfoil.c_l.c_l);
            alphaMax = max(airfoil.c_l.alpha);
            fprintf("Airfoil ""%s""\n" + ...
                    "\ta0 = %.4f 1/deg\n" + ...
                    "\talpha_L0 = %.2f deg\n" + ...
                    "\talphaMax = %.2f deg\n" + ...
                    "\tcl_max = %.4f\n", airfoil.name, airfoil.a0, airfoil.alpha_L0, alphaMax, cl_max);
        end
    end

    methods (Access = private)

        function c_l = Getc_l(obj, alpha)
        % Calculates c_l based on alpha using airfoil object properties
        % -----------------------------------------------------------------
            c_l = obj.a0 .* (alpha - obj.alpha_L0);
            return;
        end
    end
end