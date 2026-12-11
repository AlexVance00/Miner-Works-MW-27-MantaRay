% Runs every configuration in simSettings.m and saves each one's results
% as an EnduranceSim object in its own .mat file. Nothing is printed but
% where each file went: disp(sims(k)) prints configuration k's full results,
% and summary(sims) compares them.
%
% Workflow
%   1) Read simSettings.m and split settings.configs into configurations
%   2) Make a folder for this run, results/<date>_<time>
%   3) For each configuration: run it (EnduranceSim), and save it as
%       config<k>.mat, with its calculation trace as config<k>_calcTrace.txt
% -------------------------------------------------------------------------
% Dependencies
%   1) simSettings.m
%   2) src/ and trace/ (added to the path below)
% -------------------------------------------------------------------------
% Assumptions
%   1) See simulateConfiguration.m for the engineering assumptions
% -------------------------------------------------------------------------
% Comments
%   1) Was flightEnvelopeSizer.m. Its inputs are now in simSettings.m and
%       its analysis in src/simulateConfiguration.m
%   2) Load a saved run with EnduranceSim.fromFile(file)
% -------------------------------------------------------------------------
% Sources
%   None listed yet
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github), partially with Claude
% Opus 5.5 (Medium)
% -------------------------------------------------------------------------

clc
clear
close all

projectFolder = fileparts(mfilename("fullpath"));
addpath(fullfile(projectFolder, "src"), fullfile(projectFolder, "trace"));

%% 1) Settings and configurations
settings = simSettings();
configList = EnduranceSim.split(settings.configs);

%% 2) Folder for this run
runFolder = fullfile(projectFolder, "results", string(datetime("now", "Format", "yyyyMMdd_HHmmss")));
mkdir(runFolder);

%% 3) Run and save each configuration
sims = EnduranceSim.empty;
for k = 1:numel(configList)
    traceFile = fullfile(runFolder, sprintf("config%d_calcTrace.txt", k));
    thisSim = EnduranceSim(settings, configList(k), traceFile);
    file = thisSim.saveTo(fullfile(runFolder, sprintf("config%d.mat", k)));
    sims = [sims, thisSim]; %#ok<AGROW>
    fprintf("Configuration %d of %d saved to %s\n", k, numel(configList), file);
end
fprintf("\ndisp(sims(k)) prints configuration k's results, and summary(sims) compares them\n");
