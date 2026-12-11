% Calculation trace, part 2: every flight mode of one aero model and
% weight case (takeoff, climb, cruise, max speed, turning, descent,
% landing)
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
%   1) Run at the end of each pass of the section 6 loop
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

tracer.section("MODE ANALYSES: " + thisWeightCaseName);
tr_N = numMotors;
tr_L = totalThrustLosses;
tr_mps = vStall / ft_per_m; % stall speed, m/s

tracer.sub("Weight and stall speed");
tracer.equation("W_SI", "W_lbf * N_per_lbf", W_SI, "N", "W_lbf", W_lbf, "N_per_lbf", N_per_lbf);
tracer.equation("vStall_SI", "sqrt(2 * W_SI / (rho_SI * S_SI * CLmax))", tr_mps, "m/s", ...
    "W_SI", W_SI, "rho_SI", rho_SI, "S_SI", S_SI, "CLmax", CLMax);
tracer.equation("vStall", "vStall_SI * ft_per_m", vStall, "ft/s", "vStall_SI", tr_mps, "ft_per_m", ft_per_m);

%% Takeoff
tracer.sub("Takeoff");
tracer.equation("vTakeoff", "1.1 * vStall", vTakeoff, "ft/s", "vStall", vStall);
tracer.equation("SR", "3 * vTakeoff", SR, "ft", "vTakeoff", vTakeoff);
tracer.drag(aero, "CDTakeoff", CLTakeoff, CDTakeoff);
tracer.equation("qAvg", "0.5 * rho * (0.7 * vTakeoff)^2", qAvgGroundroll, "lbf/ft^2", "rho", rho, "vTakeoff", vTakeoff);
tracer.note("Takeoff thrust is the most the propulsion system gives at 0.7 vTakeoff");
tracer.propPower("Takeoff", PStateTakeoff, motorPropAssy, bc, 0.7 * vTakeoff / ft_per_m, esc, tr_N, tr_L);
tracer.equation("TGroundroll", "TUsed / N_per_lbf", TGroundroll, "lbf", "TUsed", PStateTakeoff.TUsed, "N_per_lbf", N_per_lbf);
tracer.equation("accel", "g0 * (T / W - mu - (CD - mu * CL) * q * S / W)", accelGroundroll, "ft/s^2", ...
    "g0", g0, "T", TGroundroll, "W", W_lbf, "mu", muGroundroll, "CD", CDTakeoff, "CL", CLTakeoff, "q", qAvgGroundroll, "S", S);
if accelGroundroll > 0
    tracer.equation("distGroundroll", "vTakeoff^2 / (2 * accel) + SR", distGroundroll, "ft", "vTakeoff", vTakeoff, "accel", accelGroundroll, "SR", SR);
    tracer.equation("tGroundroll", "vTakeoff / accel", tGroundroll, "s", "vTakeoff", vTakeoff, "accel", accelGroundroll);
end
if flagCanClimb
    tracer.equation("vTransition", "1.15 * vStall", vTransition, "ft/s", "vStall", vStall);
    tracer.equation("RTransition", "vTransition^2 / (0.2 * g0)", RTransition, "ft", "vTransition", vTransition, "g0", g0);
    tracer.note("gammaClimb = %.6g rad comes from the climb point worked out under Climb below", gammayClimb);
    tracer.equation("hTransition", "R * (1 - cos(gamma))", hTransition, "ft", "R", RTransition, "gamma", gammayClimb);
    tracer.equation("sTransition", "R * sin(gamma)", sTransition, "ft", "R", RTransition, "gamma", gammayClimb);
    tracer.equation("tTransition", "R * gamma / vTransition", tTransition, "s", "R", RTransition, "gamma", gammayClimb, "vTransition", vTransition);
end
tracer.equation("distTakeoff", "distGroundroll + sTransition", distTakeoff, "ft", "distGroundroll", distGroundroll, "sTransition", sTransition);
tracer.equation("tTakeoff", "tGroundroll + tRotation + tTransition", tTakeoff, "s", ...
    "tGroundroll", tGroundroll, "tRotation", tRotation, "tTransition", tTransition);

%% Climb
tracer.sub("Climb");
if flagCanClimb
    [tr_r, tr_c] = ind2sub(size(vArray), idxClimb);
    tracer.note("Best climb point is searched over %d speeds at each RPM block (v >= 1.2 vStall). Only the winning point is shown: %d RPM", size(vArray, 1), RPMArray(tr_c));
    tr_v = vArray(idxClimb);
    tr_blk = motorPropAssy.perfData.(bc).("RPM" + sprintf("%d", RPMArray(tr_c)));
    tracer.equation("v", "vStall + (r - 1) / (n - 1) * (vPropMax - vStall)", tr_v, "ft/s", ...
        "vStall", vStall, "r", tr_r, "n", size(vArray, 1), "vPropMax", vPropMaxArray(tr_c));
    tr_T1 = TAArray(idxClimb) / (tr_N * (1 - tr_L));
    tracer.lookup("TPerMotor", tr_v / ft_per_m, tr_blk.v, tr_blk.T, tr_T1, "N", "prop table (v m/s, T N)");
    tracer.equation("TA", "TPerMotor * numMotors * (1 - loss)", TAArray(idxClimb), "N", "TPerMotor", tr_T1, "numMotors", tr_N, "loss", tr_L);
    tracer.equation("q", "0.5 * rho * v^2", qArray(idxClimb), "lbf/ft^2", "rho", rho, "v", tr_v);
    tracer.equation("CL", "W / (q * S)", CLArray(idxClimb), "", "W", W_lbf, "q", qArray(idxClimb), "S", S);
    tracer.drag(aero, "CD", CLArray(idxClimb), CDArray(idxClimb));
    tracer.equation("D", "q * CD * S * N_per_lbf", DArray(idxClimb), "N", "q", qArray(idxClimb), "CD", CDArray(idxClimb), "S", S, "N_per_lbf", N_per_lbf);
    tracer.equation("gammaClimb", "asin((TA - D) / W_SI)", gammayClimb, "rad", "TA", TAArray(idxClimb), "D", DArray(idxClimb), "W_SI", W_SI);
    tracer.angle(aero, "alphaTrim", CLArray(idxClimb), alphaTrimArray(idxClimb));
    tracer.propPower("Climb", PStateClimb, motorPropAssy, bc, vClimb / ft_per_m, esc, tr_N, tr_L);
    tracer.equation("gamma", "asin((TUsed - D) / W_SI)", gammayClimbActual, "rad", "TUsed", PStateClimb.TUsed, "D", TRArray(idxClimb), "W_SI", W_SI);
    tracer.equation("rateOfClimb", "vClimb * sin(gamma)", rateOfClimb, "ft/s", "vClimb", vClimb, "gamma", gammayClimbActual);
    tracer.equation("hClimb", "max(hOp - hTransition, 0)", hClimb, "ft", "hOp", operatingAltitude, "hTransition", hTransition);
    if rateOfClimb > 0
        tracer.equation("tClimb", "hClimb / rateOfClimb", tClimb, "s", "hClimb", hClimb, "rateOfClimb", rateOfClimb);
    end
else
    tracer.note("Can't climb, nothing to trace");
end

%% Cruise
tracer.sub("Cruise");
tracer.note("Max L/D is searched over %d CL values up to CLmax, the winner is CL = %.6g", AeroModel.bestLDGridCount, bestLD.CL);
tracer.drag(aero, "CDBest", bestLD.CL, bestLD.CD);
tracer.equation("LDmax", "CL / CD", bestLD.LD, "", "CL", bestLD.CL, "CD", bestLD.CD);
tracer.equation("vMaxLD", "sqrt(W * 2 / rho / CL / S)", vCruiseUnclamped, "ft/s", "W", W_lbf, "rho", rho, "CL", bestLD.CL, "S", S);
tracer.note("Cruise speed used is %.6g ft/s (the larger of vMaxLD and minCruiseToStall x vStall, unless the prop can't hold it)", vCruise);
tracer.equation("CLCruise", "W * 2 / rho / v^2 / S", CLCruise, "", "W", W_lbf, "rho", rho, "v", vCruise, "S", S);
tracer.drag(aero, "CDCruise", CLCruise, CDCruise);
tracer.equation("q", "0.5 * rho * v^2", qCruise, "lbf/ft^2", "rho", rho, "v", vCruise);
tracer.equation("TCruise", "CD * q * S", TCruise, "lbf", "CD", CDCruise, "q", qCruise, "S", S);
tracer.angle(aero, "alphaCruise", CLCruise, alphaCruise);
tracer.equation("LDCruise", "CL / CD", LDCruise, "", "CL", CLCruise, "CD", CDCruise);
tracer.propPower("Cruise", PStateCruise, motorPropAssy, bc, vCruise / ft_per_m, esc, tr_N, tr_L);

%% Max speed
tracer.sub("Max speed");
if ~isempty(idxMax)
    tr_c = size(vArray, 2);
    tr_blk = motorPropAssy.perfData.(bc).("RPM" + sprintf("%d", RPMArray(tr_c)));
    tracer.note("Max speed is where thrust available at %d RPM drops to the drag, between two of the %d swept speeds", RPMArray(tr_c), numel(vTop));
    for tr_k = idxMax:min(idxMax + 1, numel(vTop))
        tr_s = sprintf("_%d", tr_k);
        tr_T1 = TAArray(tr_k, tr_c) / (tr_N * (1 - tr_L));
        tracer.lookup("TPerMotor" + tr_s, vTop(tr_k) / ft_per_m, tr_blk.v, tr_blk.T, tr_T1, "N", "prop table (v m/s, T N)");
        tracer.equation("TA" + tr_s, "T * numMotors * (1 - loss)", TAArray(tr_k, tr_c), "N", "T", tr_T1, "numMotors", tr_N, "loss", tr_L);
        tracer.equation("q" + tr_s, "0.5 * rho * v^2", qArray(tr_k, tr_c), "lbf/ft^2", "rho", rho, "v", vTop(tr_k));
        tracer.equation("CL" + tr_s, "W / (q * S)", CLArray(tr_k, tr_c), "", "W", W_lbf, "q", qArray(tr_k, tr_c), "S", S);
        tracer.drag(aero, "CD" + tr_s, CLArray(tr_k, tr_c), CDArray(tr_k, tr_c));
        tracer.equation("D" + tr_s, "q * CD * S * N_per_lbf", DArray(tr_k, tr_c), "N", ...
            "q", qArray(tr_k, tr_c), "CD", CDArray(tr_k, tr_c), "S", S, "N_per_lbf", N_per_lbf);
        tracer.equation("TNet" + tr_s, "TA - D", TNetTop(tr_k), "N", "TA", TAArray(tr_k, tr_c), "D", DArray(tr_k, tr_c));
    end
    if idxMax < numel(vTop)
        tracer.equation("vMax", "v1 + n1 / (n1 - n2) * (v2 - v1)", vMax, "ft/s", ...
            "v1", vTop(idxMax), "v2", vTop(idxMax + 1), "n1", TNetTop(idxMax), "n2", TNetTop(idxMax + 1));
    end
    tracer.note("TMax is the thrust available at vMax (equal to the drag there), not the most thrust the system can make");
    tracer.lookup("TMax", vMax, vTop, TAArray(:, end), TMax, "N", "the swept (v ft/s, TA N) points");
    tracer.propPower("Max speed", PStateMax, motorPropAssy, bc, vMax / ft_per_m, esc, tr_N, tr_L);
else
    tracer.note("No max speed, nothing to trace");
end

%% Level turn
tracer.sub("Level turn");
tracer.equation("WS", "W / S", WS, "lbf/ft^2", "W", W_lbf, "S", S);
tracer.equation("vCorner", "sqrt(2 * nMax * WS / (rho * CLmax))", vCorner, "ft/s", "nMax", nMaxStructural, "WS", WS, "rho", rho, "CLmax", CLMax);
if vCorner <= vTurnMax
    tracer.equation("turnRate", "g0 * sqrt(nMax^2 - 1) / vCorner * 180 / pi", psiDotCorner, "deg/s", "g0", g0, "nMax", nMaxStructural, "vCorner", vCorner);
    tracer.equation("radius", "vCorner^2 / (g0 * sqrt(nMax^2 - 1))", RCorner, "ft", "vCorner", vCorner, "g0", g0, "nMax", nMaxStructural);
end
if ~isnan(psiDotSustMax)
    tracer.note("Best sustained turn is searched over %d speeds and 200 load factors, only the winner is shown", numel(vTurn));
    tracer.equation("q", "0.5 * rho * v^2", qTurn(iSust), "lbf/ft^2", "rho", rho, "v", vTurn(iSust));
    tracer.lookup("TA", vTurn(iSust), vArray(:, end), TAArray(:, end) / N_per_lbf, TATurn(iSust), "lbf", "the swept (v ft/s, TA lbf) points");
    tr_CL = nSust(iSust) * W_lbf / (qTurn(iSust) * S);
    tracer.equation("CL", "n * W / (q * S)", tr_CL, "", "n", nSust(iSust), "W", W_lbf, "q", qTurn(iSust), "S", S);
    tr_CD = aero.CDofCL(tr_CL);
    tracer.drag(aero, "CD", tr_CL, tr_CD);
    tracer.equation("D", "CD * q * S", tr_CD * qTurn(iSust) * S, "lbf", "CD", tr_CD, "q", qTurn(iSust), "S", S);
    tracer.equation("turnRate", "g0 * sqrt(n^2 - 1) / v * 180 / pi", psiDotSustMax, "deg/s", "g0", g0, "n", nSust(iSust), "v", vTurn(iSust));
end

%% Turning mode
tracer.sub("Turning mode");
tracer.equation("n", "1 / cos(bank * pi / 180)", nTurning, "", "bank", turnBankAngleDeg);
tracer.equation("v", "max(vCruise, 1.2 * vStall * sqrt(n))", vTurning, "ft/s", "vCruise", vCruise, "vStall", vStall, "n", nTurning);
tracer.equation("q", "0.5 * rho * v^2", qTurning, "lbf/ft^2", "rho", rho, "v", vTurning);
tracer.equation("CL", "n * W / (q * S)", CLTurning, "", "n", nTurning, "W", W_lbf, "q", qTurning, "S", S);
tracer.drag(aero, "CD", CLTurning, CDTurning);
tracer.equation("T", "CD * q * S", TTurning, "lbf", "CD", CDTurning, "q", qTurning, "S", S);
tracer.equation("turnRate", "g0 * sqrt(n^2 - 1) / v * 180 / pi", psiDotTurning, "deg/s", "g0", g0, "n", nTurning, "v", vTurning);
tracer.equation("radius", "v^2 / (g0 * sqrt(n^2 - 1))", RTurning, "ft", "v", vTurning, "g0", g0, "n", nTurning);
tracer.propPower("Turning", PStateTurning, motorPropAssy, bc, vTurning / ft_per_m, esc, tr_N, tr_L);

%% Descent
tracer.sub("Descent");
tracer.equation("vDescent", "ratio * vStall", vDescent, "ft/s", "ratio", descentSpeedRatio, "vStall", vStall);
tracer.equation("q", "0.5 * rho * v^2", qDescent, "lbf/ft^2", "rho", rho, "v", vDescent);
tracer.equation("CL", "W / (q * S)", CLDescent, "", "W", W_lbf, "q", qDescent, "S", S);
tracer.drag(aero, "CD", CLDescent, CDDescent);
tracer.equation("D", "CD * q * S", DDescent, "lbf", "CD", CDDescent, "q", qDescent, "S", S);
tracer.equation("TReq", "D - W * sin(angle * pi / 180)", TDescentReq, "lbf", "D", DDescent, "W", W_lbf, "angle", descentAngleDeg);
if flagDescentPowered
    tracer.propPower("Descent", PStateDescent, motorPropAssy, bc, vDescent / ft_per_m, esc, tr_N, tr_L);
else
    tracer.note("Thrust would be negative, so it glides with motors off");
    tracer.equation("gamma", "asin(D / W)", gammaDescent, "rad", "D", DDescent, "W", W_lbf);
end
tracer.equation("sinkRate", "vDescent * sin(gamma)", sinkRateDescent, "ft/s", "vDescent", vDescent, "gamma", gammaDescent);
tracer.equation("hDescent", "max(hOp - hObstacle, 0)", hDescent, "ft", "hOp", operatingAltitude, "hObstacle", hObstacleLanding);
tracer.equation("distDescent", "h / tan(gamma)", distDescent, "ft", "h", hDescent, "gamma", gammaDescent);
tracer.equation("tDescent", "h / sinkRate", tDescent, "s", "h", hDescent, "sinkRate", sinkRateDescent);

%% Landing
tracer.sub("Landing");
tracer.equation("vApproach", "ratio * vStall", vApproach, "ft/s", "ratio", approachSpeedRatio, "vStall", vStall);
tracer.equation("vFlare", "ratio * vStall", vFlare, "ft/s", "ratio", flareSpeedRatio, "vStall", vStall);
tracer.equation("vTouchdown", "ratio * vStall", vTouchdown, "ft/s", "ratio", touchdownSpeedRatio, "vStall", vStall);
tracer.equation("q", "0.5 * rho * v^2", qApproach, "lbf/ft^2", "rho", rho, "v", vApproach);
tracer.equation("CL", "W / (q * S)", CLApproach, "", "W", W_lbf, "q", qApproach, "S", S);
tr_CD = aero.CDofCL(CLApproach);
tracer.drag(aero, "CDClean", CLApproach, tr_CD);
tracer.equation("CD", "CDClean + paddles * dCD", CDApproach, "", "CDClean", tr_CD, "paddles", double(flagPaddlesApproach), "dCD", dCDDragPaddles);
tracer.equation("D", "CD * q * S", DApproach, "lbf", "CD", CDApproach, "q", qApproach, "S", S);
tracer.equation("TReq", "D - W * sin(angle * pi / 180)", TApproachReq, "lbf", "D", DApproach, "W", W_lbf, "angle", approachAngleDeg);
if flagApproachPowered
    tracer.propPower("Approach", PStateApproach, motorPropAssy, bc, vApproach / ft_per_m, esc, tr_N, tr_L);
else
    tracer.note("Thrust would be negative, so it glides with motors off");
    tracer.equation("gammaA", "asin(D / W)", gammaA, "rad", "D", DApproach, "W", W_lbf);
end
tracer.equation("RFlare", "vFlare^2 / (0.2 * g0)", RFlare, "ft", "vFlare", vFlare, "g0", g0);
tracer.equation("hFlare", "R * (1 - cos(gammaA))", hFlare, "ft", "R", RFlare, "gammaA", gammaA);
tracer.equation("distFlare", "R * sin(gammaA)", distFlare, "ft", "R", RFlare, "gammaA", gammaA);
tracer.equation("tFlare", "R * gammaA / vFlare", tFlare, "s", "R", RFlare, "gammaA", gammaA, "vFlare", vFlare);
tracer.equation("hApproach", "max(hObstacle - hFlare, 0)", hApproach, "ft", "hObstacle", hObstacleLanding, "hFlare", hFlare);
tracer.equation("distApproach", "h / tan(gammaA)", distApproach, "ft", "h", hApproach, "gammaA", gammaA);
tracer.equation("tApproach", "h / (vApproach * sin(gammaA))", tApproach, "s", "h", hApproach, "vApproach", vApproach, "gammaA", gammaA);
tracer.equation("distFreeRoll", "vTouchdown * tFreeRoll", distFreeRoll, "ft", "vTouchdown", vTouchdown, "tFreeRoll", tFreeRoll);
tracer.equation("CLRoll", "CLGround + paddles * dCL", CLRoll, "", "CLGround", CLLandingRoll, "paddles", double(flagDragPaddles), "dCL", dCLDragPaddles);
tr_CD = aero.CDofCL(CLLandingRoll);
tracer.drag(aero, "CDGround", CLLandingRoll, tr_CD);
tracer.equation("CDRoll", "CDGround + paddles * dCD", CDRoll, "", "CDGround", tr_CD, "paddles", double(flagDragPaddles), "dCD", dCDDragPaddles);
if flagReverseThrust
    tracer.propPower("Reverse thrust", PStateReverse, motorPropAssy, bc, 0.7 * vTouchdown / ft_per_m, esc, tr_N, tr_L);
end
tracer.equation("KT", "-(mu + TReverse / W)", KTBrake, "", "mu", muLandingRoll, "TReverse", TReverse, "W", W_lbf);
tracer.equation("KA", "rho / (2 * WS) * (mu * CL - CD)", KABrake, "s^2/ft^2", "rho", rho, "WS", WS, "mu", muLandingRoll, "CL", CLRoll, "CD", CDRoll);
if KABrake < 0
    tracer.equation("distBrake", "log(KT / (KT + KA * v^2)) / (2 * g0 * KA)", distBrake, "ft", "KT", KTBrake, "KA", KABrake, "v", vTouchdown, "g0", g0);
    tracer.equation("tBrake", "atan(v * sqrt(KA / KT)) / (g0 * sqrt(KT * KA))", tBrake, "s", "v", vTouchdown, "KA", KABrake, "KT", KTBrake, "g0", g0);
else
    tracer.equation("distBrake", "v^2 / (2 * g0 * -KT)", distBrake, "ft", "v", vTouchdown, "g0", g0, "KT", KTBrake);
    tracer.equation("tBrake", "v / (g0 * -KT)", tBrake, "s", "v", vTouchdown, "g0", g0, "KT", KTBrake);
end
tracer.equation("distLanding", "distApproach + distFlare + distFreeRoll + distBrake", distLanding, "ft", ...
    "distApproach", distApproach, "distFlare", distFlare, "distFreeRoll", distFreeRoll, "distBrake", distBrake);
tracer.equation("tLanding", "tApproach + tFlare + tFreeRoll + tBrake", tLanding, "s", ...
    "tApproach", tApproach, "tFlare", tFlare, "tFreeRoll", tFreeRoll, "tBrake", tBrake);
tracer.equation("PAvgLanding", "PApp * (tApproach + tFlare) / tLanding + PRev * tBrake / tLanding", PAvgLanding, "W", ...
    "PApp", PBatteryApproach, "tApproach", tApproach, "tFlare", tFlare, "tLanding", tLanding, "PRev", PStateReverse.PBattery, "tBrake", tBrake);
