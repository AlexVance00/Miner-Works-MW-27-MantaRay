% Calculation trace, part 4: glide and max thrust of one case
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
%   1) Run at the end of each pass of the section 8 loop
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

tracer.section("GLIDE AND MAX THRUST: " + thisWeightCaseName);
tr_idx = [iBestGlide, iMinSink];
tr_what = ["Best glide", "Min sink"];
for tr_k = 1:2
    tr_i = tr_idx(tr_k);
    tracer.sub(tr_what(tr_k));
    tracer.note("Searched over %d CL values, the winner is CL = %.6g", numel(CLGlide), CLGlide(tr_i));
    tracer.drag(aero, "CD", CLGlide(tr_i), CDGlide(tr_i));
    tracer.equation("gamma", "atan(CD / CL)", gammaGlide(tr_i), "rad", "CD", CDGlide(tr_i), "CL", CLGlide(tr_i));
    tracer.equation("v", "sqrt(2 * W * cos(gamma) / (rho * S * CL))", vGlide(tr_i), "ft/s", ...
        "W", W_lbf, "gamma", gammaGlide(tr_i), "rho", rho, "S", S, "CL", CLGlide(tr_i));
    tracer.equation("sinkRate", "v * sin(gamma)", sinkGlide(tr_i), "ft/s", "v", vGlide(tr_i), "gamma", gammaGlide(tr_i));
    tracer.equation("glideRatio", "CL / CD", CLGlide(tr_i) / CDGlide(tr_i), "", "CL", CLGlide(tr_i), "CD", CDGlide(tr_i));
end
tracer.propPower("Max thrust, static", PStateStatic, motorPropAssy, bc, 0, esc, numMotors, totalThrustLosses);
tracer.propPower("Max thrust, at stall speed", PStateMaxStall, motorPropAssy, bc, vStall / ft_per_m, esc, numMotors, totalThrustLosses);
