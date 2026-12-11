% Opens a file dialog to pick a saved EnduranceSim (.mat file from
% runEnduranceSim.m), loads it as loadedSim and prints its results.
%
% Workflow
%   1) Pick a .mat file, starting in results/
%   2) Load it into the workspace as loadedSim
%   3) Print its full results, the same as the console showed for that run
% -------------------------------------------------------------------------
% Dependencies
%   1) src/EnduranceSim.m (added to the path below, so MATLAB knows the
%       class when loading)
% -------------------------------------------------------------------------
% Assumptions
%   1) The file was saved by EnduranceSim.saveTo, so it holds a variable
%       named sim
% -------------------------------------------------------------------------
% Comments
%   1) Cancelling the dialog loads nothing
%   2) summary(loadedSim) gives the missions per charge in a table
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

projectFolder = fileparts(mfilename("fullpath"));
addpath(fullfile(projectFolder, "src"), fullfile(projectFolder, "trace"));

%% 1) Pick a file
startFolder = fullfile(projectFolder, "results");
if ~isfolder(startFolder)
    startFolder = projectFolder;
end
[fileName, folder] = uigetfile("*.mat", "Open a saved EnduranceSim", startFolder);

%% 2) Load it, and 3) print it
if isequal(fileName, 0)
    disp("No file chosen, nothing loaded");
else
    file = fullfile(folder, fileName);
    if ~ismember("sim", who("-file", file))
        error("%s has no variable named sim, so it isn't a saved EnduranceSim", file);
    end
    loadedSim = EnduranceSim.fromFile(file);
    disp(loadedSim);
    fprintf("\nLoaded %s as loadedSim\n", file);
end
