% Calculation trace, part 1: opens the trace file, writes the known
% inputs and component data, the powertrain calibration, the takeoff
% weight build-up, and the derived values (b, AR, unit conversions)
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
%   1) Run once, at the end of section 3. Makes the tracer object
%   2) Apart from tracer, variables made here start with tr_ so they
%       don't overwrite the sizing script's own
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

tracer = CalcTrace(calcTraceFile);
tracer.section("KNOWN VALUES");
tracer.sub("Manual inputs (section 1)");
tracer.known("b_in", b * 12, "in", "span");
tracer.known("S", S, "ft^2", "planform area");
tracer.known("WAirframe", WAirframe, "oz", "with payload, no prop or power system");
tracer.known("Wp_oz", Wp * 16, "oz", "payload weight");
tracer.known("e", e, "", "Oswald efficiency factor");
tracer.known("CD0", CD0, "", "parasite drag coefficient, estimate");
tracer.known("rho", rho, "slug/ft^3", "air density");
tracer.known("g0", 32.174, "ft/s^2", "gravity");
tracer.known("ft_per_m", ft_per_m, "ft/m", "conversion");
tracer.known("N_per_lbf", N_per_lbf, "N/lbf", "conversion");
tracer.known("numMotors", numMotors, "", "motor count");
tracer.known("loss", totalThrustLosses, "", "installed thrust loss fraction");
tracer.known("operatingAltitude", operatingAltitude, "ft", "input");
tracer.known("minCruiseToStall", minCruiseToStallRatio, "", "input");
tracer.known("durationCruise", durationCruise, "s", "input");
tracer.known("durationMaxSpeed", durationMaxSpeed, "s", "input");
tracer.known("durationTurning", durationTurning, "s", "input");
tracer.known("bank", turnBankAngleDeg, "deg", "turning mode bank angle");
tracer.known("nMax", nMaxStructural, "", "structural load factor limit");
tracer.known("descentAngle", descentAngleDeg, "deg", "input");
tracer.known("descentSpeedRatio", descentSpeedRatio, "x vStall", "input");
tracer.known("hObstacle", hObstacleLanding, "ft", "input");
tracer.known("approachAngle", approachAngleDeg, "deg", "input");
tracer.known("approachRatio", approachSpeedRatio, "x vStall", "input");
tracer.known("flareRatio", flareSpeedRatio, "x vStall", "input");
tracer.known("touchdownRatio", touchdownSpeedRatio, "x vStall", "input");
tracer.known("tFreeRoll", tFreeRoll, "s", "input");
tracer.known("muRoll", muLandingRoll, "", "landing rollout friction");
tracer.known("CLRollInput", CLLandingRoll, "", "CL on the ground");
tracer.known("DF", DF, "", "battery design factor");
tracer.known("finalChargePct", finalChargePct, "%", "reserve");
tracer.known("VServos", VServos, "V", "servo supply");
tracer.known("etaBEC", etaBEC, "", "BEC efficiency");

tracer.sub("Component data (config files)");
tr_bc = string(fieldnames(motorPropAssy.perfData));
tr_bc = tr_bc(1);
tracer.known("kv", motorPropAssy.motor.kv, "RPM/V", motorPropAssy.motor.name);
tracer.known("Io", motorPropAssy.motor.I_o, "A", motorPropAssy.motor.name);
tracer.known("R", motorPropAssy.motor.R, "ohm", motorPropAssy.motor.name);
tracer.known("VBatt", motorPropAssy.perfData.(tr_bc).V, "V", "3.7 V per cell, used for the motors");
tracer.known("RPMmax", motorPropAssy.perfData.(tr_bc).RPMmax, "RPM", "motor datasheet for this prop");
if isfield(motorPropAssy.perfData.(tr_bc), "topBlock")
    tr_top = motorPropAssy.perfData.(tr_bc).topBlock;
    tracer.note("The top prop data block (RPMmax) is interpolated, %.6g of the way from the %d to the %d RPM block", tr_top.frac, tr_top.RPMLo, tr_top.RPMHi);
end
tracer.known("etaESC", esc.eta, "", "ESC efficiency estimate");
tracer.known("VBEC", esc.VBEC, "V", esc.name);
tracer.known("capacity", battery.capacity, "mAh", battery.name);
tracer.known("V_pack", battery.V, "V", battery.name);
tracer.known("CRate", battery.CRate, "1/hr", battery.name);
tracer.known("I_receiver", receiver.I_operating, "A", receiver.name);

if isfield(motorPropAssy.perfData.(tr_bc), "calibration")
    tr_cal = motorPropAssy.perfData.(tr_bc).calibration;
    tr_bench = motorPropAssy.perfData.(tr_bc).bench;
    tracer.section("POWERTRAIN CALIBRATION (ESC input to prop)");
    tracer.known("Vbench", tr_bench.V, "V", "bench test with this prop");
    tracer.known("Ibench", tr_bench.I, "A", "bench test, per motor");
    tracer.known("RPMbench", tr_bench.RPM, "RPM", "bench test");
    tracer.known("Pprop", tr_cal.Pprop, "W", "prop data, static, at RPMbench");
    tr_EMF = tr_bench.RPM / motorPropAssy.motor.kv;
    tracer.equation("EMF", "RPMbench / kv", tr_EMF, "V", "RPMbench", tr_bench.RPM, "kv", motorPropAssy.motor.kv);
    tracer.equation("REff", "(Vbench - EMF) / Ibench", tr_cal.REff, "ohm", "Vbench", tr_bench.V, "EMF", tr_EMF, "Ibench", tr_bench.I);
    tracer.equation("IoEff", "Ibench - Pprop / EMF", tr_cal.IoEff, "A", "Ibench", tr_bench.I, "Pprop", tr_cal.Pprop, "EMF", tr_EMF);
end

tracer.section("DERIVED VALUES");
tracer.equation("b", "b_in / 12", b, "ft", "b_in", b * 12);
tracer.equation("WMotors", "numMotors * (mMotor + mProp + mESC) * kgToOz", ...
    (motorPropAssy.W + esc.W) * numMotors * kgToOz, "oz", "numMotors", numMotors, ...
    "mMotor", motorPropAssy.motor.W, "mProp", motorPropAssy.propeller.W, "mESC", esc.W, "kgToOz", kgToOz);
tracer.equation("WServos", "sumOfCountTimesMass * kgToOz", WServosKg * kgToOz, "oz", ...
    "sumOfCountTimesMass", WServosKg, "kgToOz", kgToOz);
tracer.equation("WRxBatt", "(mReceiver + mBattery) * kgToOz", (receiver.W + battery.W) * kgToOz, "oz", ...
    "mReceiver", receiver.W, "mBattery", battery.W, "kgToOz", kgToOz);
tracer.equation("WPowerPlant", "WMotors + WServos + WRxBatt", WPowerPlant, "oz", ...
    "WMotors", (motorPropAssy.W + esc.W) * numMotors * kgToOz, "WServos", WServosKg * kgToOz, ...
    "WRxBatt", (receiver.W + battery.W) * kgToOz);
tracer.equation("W", "(WAirframe + WPowerPlant) / 16", W, "lbf", "WAirframe", WAirframe, "WPowerPlant", WPowerPlant);
tracer.equation("Wp", "Wp_oz / 16", Wp, "lbf", "Wp_oz", Wp * 16);
tracer.equation("W0", "W - Wp", W0, "lbf", "W", W, "Wp", Wp);
tracer.equation("AR", "b^2 / S", AR, "", "b", b, "S", S);
tracer.equation("S_SI", "S / ft_per_m^2", S / ft_per_m^2, "m^2", "S", S, "ft_per_m", ft_per_m);
tracer.equation("rho_SI", "rho * N_per_lbf * ft_per_m^4", rho * N_per_lbf * ft_per_m^4, "kg/m^3", ...
    "rho", rho, "N_per_lbf", N_per_lbf, "ft_per_m", ft_per_m);
for tr_i = 1:numel(aeroModels)
    tr_aero = aeroModels{tr_i};
    tracer.sub("Aero model: " + tr_aero.label);
    if tr_aero.liftSource == "airfoil"
        tr_a0 = airfoil.a0 * 180 / pi;
        tracer.equation("a0", "a0_deg * 180 / pi", tr_a0, "1/rad", "a0_deg", airfoil.a0);
        tracer.equation("a", "a0 / (1 + a0 / (pi * e * AR))", tr_aero.a, "1/rad", "a0", tr_a0, "e", e, "AR", AR);
        tracer.equation("alphaL0", "alphaL0_deg / 180 * pi", tr_aero.alphaL0, "rad", "alphaL0_deg", airfoil.alpha_L0);
        tracer.note("CLmax = %.6g, knockdown times the airfoil's highest 2D cl (limited to the sim table if it supplies drag)", tr_aero.CLmax);
    else
        tracer.note("CLmax = %.6g, the highest CL in the %s table", tr_aero.CLmax, wingBody.name);
    end
end
