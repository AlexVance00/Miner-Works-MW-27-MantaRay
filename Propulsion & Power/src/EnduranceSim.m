% Results of one configuration of components (airfoil, motor, propeller,
% ESC, receiver, battery, servos, wing-body sim). Making one runs
% simulateConfiguration.m and keeps its results, the inputs it ran with,
% and everything it printed. disp() prints that output again, the same as
% the console showed for a run of the old flightEnvelopeSizer.m.
%
% Usage
%   settings = simSettings();
%   configList = EnduranceSim.split(settings.configs);
%   thisSim = EnduranceSim(settings, configList(1), traceFile);
%   thisSim.saveTo("config1.mat");
%   disp(thisSim)                     % full printout
%   summary([sim1, sim2])             % missions per charge, side by side
%   thisSim = EnduranceSim.fromFile("config1.mat");
% -------------------------------------------------------------------------
% Dependencies
%   1) simulateConfiguration.m and everything it uses
% -------------------------------------------------------------------------
% Assumptions
%   1) settings comes from simSettings.m, and configs is one element of
%       EnduranceSim.split(settings.configs)
% -------------------------------------------------------------------------
% Comments
%   1) The run's console output, warnings included, is captured instead of
%       shown, and kept in report
%   2) Value class. Saved .mat files hold one variable, sim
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
classdef EnduranceSim

    properties (SetAccess = private)
        configs         % config names of this configuration (struct)
        settings        % the simSettings struct it ran with
        results         % struct returned by simulateConfiguration
        report          % everything the run printed, what disp() prints
        calcTraceFile   % calculation trace the run wrote, "" if none
        created         % when it ran (datetime)
    end

    methods

        function obj = EnduranceSim(settings, configs, calcTraceFile)
        % Runs one configuration and keeps its results
        % -----------------------------------------------------------------
            arguments
                settings (1,1) struct
                configs (1,1) struct
                calcTraceFile (1,1) string = "calcTrace.txt"
            end
            if ~settings.flagCalcTrace
                calcTraceFile = "";
            end
            obj.settings = settings;
            obj.configs = configs;
            obj.calcTraceFile = calcTraceFile;
            obj.created = datetime("now");
            % evalc runs the analysis here and returns what it printed
            simResults = struct();
            obj.report = evalc("simResults = simulateConfiguration(settings, configs, calcTraceFile);");
            obj.results = simResults;
        end

        function disp(obj)
        % Prints each sim's run output, as the console showed it
        % -----------------------------------------------------------------
            for k = 1:numel(obj)
                fprintf("%s", obj(k).report);
            end
        end

        function file = saveTo(obj, file)
        % Saves the sim to a .mat file, as the variable sim
        % -----------------------------------------------------------------
            sim = obj; % saved by name below
            save(file, "sim");
        end

        function T = summary(obj)
        % One row per sim and case (aero model x weight): its main
        % components, missions per charge and endurance
        % -----------------------------------------------------------------
            rows = {};
            for k = 1:numel(obj)
                r = obj(k).results;
                for ir = 1:numel(r.caseResults)
                    pw = r.caseResults(ir).power;
                    rows(end+1, :) = {k, obj(k).configs.motor, obj(k).configs.propeller, obj(k).configs.battery, ...
                        r.caseResults(ir).name, r.EUsable / pw.ERequired, r.EUsable / (obj(k).settings.DF * pw.PAvgTotal) * 60}; %#ok<AGROW>
                end
            end
            T = cell2table(rows, "VariableNames", ["Sim", "Motor", "Propeller", "Battery", "Case", "MissionsPerCharge", "EnduranceMin"]);
        end
    end

    methods (Static)

        function list = split(configs)
        % Turns settings.configs (arrays, entry k of each makes
        % configuration k) into one struct per configuration
        % -----------------------------------------------------------------
            nameFields = ["airfoil", "motor", "propeller", "ESC", "wingBody", "receiver", "battery"];
            servoFields = ["servos", "servoCounts", "servoDutyCycles"];
            missing = setdiff([nameFields, servoFields], string(fieldnames(configs)));
            if ~isempty(missing)
                error("settings.configs is missing: %s", strjoin(missing, ", "));
            end
            n = numel(configs.airfoil);
            for f = nameFields
                if numel(configs.(f)) ~= n
                    error("settings.configs.%s has %d entries, but airfoil has %d. Every config array needs one entry per configuration", f, numel(configs.(f)), n);
                end
            end
            for f = servoFields
                if ~iscell(configs.(f)) || numel(configs.(f)) ~= n
                    error("settings.configs.%s must be a cell array with one cell per configuration (%d)", f, n);
                end
            end
            list = repmat(struct(), n, 1);
            for k = 1:n
                for f = nameFields
                    list(k).(f) = string(configs.(f)(k));
                end
                for f = servoFields
                    list(k).(f) = configs.(f){k};
                end
            end
        end

        function thisSim = fromFile(file)
        % Loads a sim saved with saveTo
        % -----------------------------------------------------------------
            loaded = load(file, "sim");
            thisSim = loaded.sim;
        end
    end
end
