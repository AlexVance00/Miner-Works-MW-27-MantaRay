% Calculation trace: glide and max thrust (section 8) of one case. Run at
% the end of each pass of the section 8 loop in flightEnvelopeSizer.m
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
