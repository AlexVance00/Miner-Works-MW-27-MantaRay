% Calculation trace: power consumption and battery (section 7) of one case.
% Run at the end of each pass of the section 7 loop in flightEnvelopeSizer.m
if ir == 1
    tracer.section("CONTROL SYSTEM POWER");
    tracer.equation("PReceiver", "I * VBEC", PReceiver, "W", "I", receiver.I_operating, "VBEC", esc.VBEC);
    tr_sum = 0;
    for tr_k = 1:numel(servos)
        [tr_IStall, tr_INoLoad] = servos(tr_k).loadCurrents(VServos);
        tracer.sub("Servo " + servos(tr_k).name + sprintf(" (entry %d)", tr_k));
        tracer.known("IStall", tr_IStall, "A", "config, at VServos");
        tracer.known("INoLoad", tr_INoLoad, "A", "config, at VServos");
        tracer.known("duty", servos(tr_k).dutyCycle, "", "fraction of time under load");
        tracer.known("count", servoCounts(tr_k), "", "how many");
        tracer.equation("PServo", "V * ((1 - duty) * INoLoad + duty * IStall)", PServoEach(tr_k), "W", ...
            "V", VServos, "duty", servos(tr_k).dutyCycle, "INoLoad", tr_INoLoad, "IStall", tr_IStall);
        tracer.equation("PGroup", "count * PServo", servoCounts(tr_k) * PServoEach(tr_k), "W", "count", servoCounts(tr_k), "PServo", PServoEach(tr_k));
        tr_sum = tr_sum + servoCounts(tr_k) * PServoEach(tr_k);
    end
    tracer.equation("PServosTotal", "sumOfGroups", PServosTotal, "W", "sumOfGroups", tr_sum);
    tracer.equation("PControls", "(PReceiver + PServosTotal) / etaBEC", PControls, "W", ...
        "PReceiver", PReceiver, "PServosTotal", PServosTotal, "etaBEC", etaBEC);
end

tracer.section("ENERGY AND BATTERY: " + thisWeightCaseName);
tracer.sub("Propulsion energy by mode");
for tr_k = 1:numModes
    tracer.equation("E_" + erase(modes.name(tr_k), " "), "P * t / 3600", modeEnergy(tr_k), "Wh", "P", modes.PAvg(tr_k), "t", modes.duration(tr_k));
end
tr_ok = find(~flagBadMode);
tr_names = "x" + string(tr_ok);
tr_pairs = [cellstr(tr_names); num2cell(modes.duration(tr_ok))];
tracer.equation("tCalc", strjoin(tr_names, " + "), tCalc, "s", tr_pairs{:});
tr_pairs = [cellstr(tr_names); num2cell(modeEnergy(tr_ok))];
tracer.equation("EProp", strjoin(tr_names, " + "), EPropCalc, "Wh", tr_pairs{:});
tracer.sub("Mission totals and battery");
tracer.equation("EControls", "PControls * tCalc / 3600", EControls, "Wh", "PControls", PControls, "tCalc", tCalc);
tracer.equation("ETotal", "EProp + EControls", ETotal, "Wh", "EProp", EPropCalc, "EControls", EControls);
tracer.equation("PAvgTotal", "ETotal / tCalc * 3600", PAvgTotal, "W", "ETotal", ETotal, "tCalc", tCalc);
tracer.equation("batteryEnergy", "capacity / 1000 * V_pack", battery.energy, "Wh", "capacity", battery.capacity, "V_pack", battery.V);
tracer.equation("ERequired", "DF * ETotal", ERequired, "Wh", "DF", DF, "ETotal", ETotal);
tracer.equation("capacityRequired", "ERequired / V_pack * 1000", capacityRequired, "mAh", "ERequired", ERequired, "V_pack", VBattery);
tracer.equation("IMaxContinuous", "CRate * capacity / 1000", battery.IMaxContinuous, "A", "CRate", battery.CRate, "capacity", battery.capacity);
tracer.equation("PPeakTotal", "PPeakMode + PControls", PPeakTotal, "W", "PPeakMode", max(modes.PPeak(~flagBadMode)), "PControls", PControls);
tracer.equation("IPeakTotal", "PPeakTotal / V_pack", IPeakTotal, "A", "PPeakTotal", PPeakTotal, "V_pack", VBattery);
