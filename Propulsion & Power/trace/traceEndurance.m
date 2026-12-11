% Calculation trace: endurance (section 9) of one case. Run at the end of
% each pass of the section 9 loop in flightEnvelopeSizer.m
tracer.section("ENDURANCE: " + caseResults(ir).name);
tracer.equation("EUsable", "batteryEnergy * (1 - finalChargePct / 100)", EUsable, "Wh", ...
    "batteryEnergy", battery.energy, "finalChargePct", finalChargePct);
tracer.equation("endurance", "EUsable / PAvgTotal * 60", EUsable / pw.PAvgTotal * 60, "min", "EUsable", EUsable, "PAvgTotal", pw.PAvgTotal);
tracer.equation("missions", "EUsable / ETotal", EUsable / pw.ETotal, "", "EUsable", EUsable, "ETotal", pw.ETotal);
tracer.equation("PCruiseTotal", "PCruise + PControls", PCruiseTotal, "W", "PCruise", modes.PAvg(modes.name == "Cruise"), "PControls", pw.PControls);
tracer.equation("cruiseEndurance", "EUsable / PCruiseTotal * 60", EUsable / PCruiseTotal * 60, "min", "EUsable", EUsable, "PCruiseTotal", PCruiseTotal);
