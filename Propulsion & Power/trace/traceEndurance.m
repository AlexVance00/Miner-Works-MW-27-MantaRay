% Calculation trace, part 5: endurance and missions per charge of one
% case
% -------------------------------------------------------------------------
% Dependencies
%   1) CalcTrace.m, through the tracer object made in traceInputs.m
%   2) The variables of simulateConfiguration.m. This is a script, not a
%       function, so it runs in that function's workspace and sees them
% -------------------------------------------------------------------------
% Assumptions
%   1) Only run from simulateConfiguration.m with flagCalcTrace on
% -------------------------------------------------------------------------
% Comments
%   1) Run at the end of each pass of the section 9 loop
%   2) Variables made here start with tr_ so they don't overwrite the
%       sizing script's own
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

tracer.section("ENDURANCE: " + caseResults(ir).name);
tracer.equation("EUsable", "batteryEnergy * (1 - finalChargePct / 100)", EUsable, "Wh", ...
    "batteryEnergy", battery.energy, "finalChargePct", finalChargePct);
tracer.equation("endurance", "EUsable / (DF * PAvgTotal) * 60", EUsable / (DF * pw.PAvgTotal) * 60, "min", "EUsable", EUsable, "DF", DF, "PAvgTotal", pw.PAvgTotal);
tracer.equation("missions", "EUsable / ERequired", EUsable / pw.ERequired, "", "EUsable", EUsable, "ERequired", pw.ERequired);
tracer.equation("PCruiseTotal", "PCruise + PControls", PCruiseTotal, "W", "PCruise", modes.PAvg(modes.name == "Cruise"), "PControls", pw.PControls);
tracer.equation("cruiseEndurance", "EUsable / (DF * PCruiseTotal) * 60", EUsable / (DF * PCruiseTotal) * 60, "min", "EUsable", EUsable, "DF", DF, "PCruiseTotal", PCruiseTotal);
