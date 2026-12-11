% Unit tests for the propulsion and power code. Each %% section below is one
% test. Run them all with:
%   results = runtests("tests/testPropulsionPower.m")
%
% What's tested
%   1) Every config in every config/*Configs.txt file loads
%   2) Airfoil polars have matching alpha, c_d and c_l columns
%   3) The powertrain calibration reproduces the motor's bench test
%   4) powerState gives a sensible operating point
%   5) phaseEnergy, stallSpeed, and the Battery and Servo math match
%       hand calculations
%   6) EnduranceSim.split pairs configurations and rejects mismatched
%       arrays
%   7) A full run of simSettings.m finishes, with no calculation trace
%       line marked CHECK
% -------------------------------------------------------------------------
% Dependencies
%   1) src/, trace/ and simSettings.m (the code before the first test adds
%       them to the path)
% -------------------------------------------------------------------------
% Assumptions
%   1) The motor and prop configs below exist and have bench test data for
%       each other
% -------------------------------------------------------------------------
% Comments
%   1) Script-based tests: the code before the first %% section runs again
%       before every test, and variables don't carry between tests
%   2) Was debugScript.m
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

projectFolder = fileparts(fileparts(mfilename("fullpath")));
addpath(projectFolder, fullfile(projectFolder, "src"), fullfile(projectFolder, "trace"));
motorName = "Cobra_C3510_16";
propName = "APC_10x5E";
escName = "Aerostar_RVS_G2_30A";
tol = 1e-9;

%% Every config loads
% Each config file's configs, by the \Name\ lines after the instructions
classes = struct("file", num2cell(["airfoil", "battery", "ESC", "motor", "propeller", "receiver", "servo", "wingBody"] + "Configs.txt"), ...
    "make", {@Airfoil, @Battery, @ESC, @Motor, @Propeller, @Receiver, @Servo, @WingBody});
failures = strings(0, 1);
for c = classes
    text = readlines(fullfile(projectFolder, "config", c.file));
    text = text(find(text == "%", 1) + 1:end);
    names = erase(text(startsWith(text, "\") & text ~= "\END\"), "\");
    assert(~isempty(names), "No configs found in " + c.file);
    for n = names'
        try
            c.make(n);
        catch err
            failures(end+1) = sprintf("%s in %s: %s", n, c.file, err.message); %#ok<AGROW>
        end
    end
end
assert(isempty(failures), "These configs don't load:" + newline + strjoin(failures, newline));

%% Airfoil polars line up
airfoils = Airfoil(["NACA2412", "E210", "e193r3"]);
for a = airfoils
    assert(isequal(a.c_d.alpha, a.c_l.alpha), a.name + ": c_d and c_l are at different angles");
    assert(all(diff(a.c_d.alpha) > 0), a.name + ": alpha isn't increasing");
    assert(~any(isnan([a.c_d.c_d; a.c_l.c_l])), a.name + ": polar has NaNs");
end

%% Calibration reproduces the bench test
% REff and IoEff are fit so that, at the bench RPM, the motor model gives
% the bench voltage and current
assy = MotorPropAssy(motorName, propName).calibratePowertrain();
for bc = string(fieldnames(assy.perfData))'
    bench = assy.perfData.(bc).bench;
    cal = assy.perfData.(bc).calibration;
    EMF = bench.RPM / assy.motor.kv;
    assert(abs(EMF + bench.I * cal.REff - bench.V) < 1e-9, "Calibrated voltage doesn't match the bench test");
    assert(abs(cal.Pprop / EMF + cal.IoEff - bench.I) < 1e-9, "Calibrated current doesn't match the bench test");
    assert(cal.REff > 0 && cal.IoEff >= 0, "Calibration gave a nonphysical REff or IoEff");
end

%% powerState gives a sensible operating point
assy = MotorPropAssy(motorName, propName).calibratePowertrain();
esc = ESC(escName);
bc = string(fieldnames(assy.perfData));
state = PerformanceUtils.powerState(assy, bc(1), 33.43 / 3.281, 3.16 / 0.224809, esc, ...
    numMotors = 2, thrustLossFraction = 0.2);
assert(state.feasible, "Example operating point should be reachable");
assert(state.throttle > 0 && state.throttle <= 1, "Throttle outside 0 to 1");
assert(state.RPM > 0 && state.RPM <= assy.perfData.(bc(1)).RPMmax, "RPM outside 0 to RPMmax");
assert(state.PBattery > state.PShaft, "Battery power should exceed shaft power (losses)");
% More thrust at the same speed needs more power
state2 = PerformanceUtils.powerState(assy, bc(1), 33.43 / 3.281, 1.2 * 3.16 / 0.224809, esc, ...
    numMotors = 2, thrustLossFraction = 0.2);
assert(state2.PBattery > state.PBattery, "Power should rise with thrust");

%% phaseEnergy matches a hand calculation
% 100 W half the time and 10 W all the time, for 1 h: 60 Wh, 60 W average,
% 110 W peak
[E, PAvg, PPeak] = PerformanceUtils.phaseEnergy([100; 10], [0.5; 1], 3600);
assert(abs(E - 60) < tol && abs(PAvg - 60) < tol && abs(PPeak - 110) < tol, "phaseEnergy is off");

%% stallSpeed matches a hand calculation
W = 40; rho = 1.225; S = 0.6; CLmax = 0.9;
assert(abs(PerformanceUtils.stallSpeed(W, rho, S, CLmax) - sqrt(2 * W / (rho * S * CLmax))) < tol, "stallSpeed is off");

%% Battery energy and current limits
battery = Battery("LiperiorEndurance_6000mAh_3S_80C");
assert(abs(battery.energy - battery.capacity / 1000 * battery.V) < tol, "Energy should be capacity times voltage");
assert(abs(battery.IMaxContinuous - battery.CRate * battery.capacity / 1000) < tol, "Max current should be C rate times capacity");

%% Servo average current is duty-weighted
servo = Servo("HS55", 0.1);
[IStall, INoLoad] = servo.loadCurrents(6);
assert(abs(servo.averageCurrent(6) - (0.9 * INoLoad + 0.1 * IStall)) < tol, "Servo average current is off");
assert(abs(servo.averagePower(6) - 6 * servo.averageCurrent(6)) < tol, "Servo power should be V times I");

%% Servo stall torque follows the listed values
servo = Servo("MG996R");
assert(abs(servo.stallTorque(4.8) - servo.Torque_4_8V) < tol && abs(servo.stallTorque(6) - servo.Torque_6V) < tol, "Torque at listed voltages is off");
assert(abs(servo.stallTorque(5.4) - mean([servo.Torque_4_8V, servo.Torque_6V])) < tol, "Torque between listed voltages should be linear");


%% EnduranceSim.split pairs configurations by index
settings = simSettings();
c = settings.configs;
two = @(x) [x, x];
for f = ["airfoil", "motor", "propeller", "ESC", "wingBody", "receiver", "battery", "servos", "servoCounts", "servoDutyCycles"]
    c.(f) = two(c.(f));
end
c.propeller(2) = "APC_8x6E";
list = EnduranceSim.split(c);
assert(numel(list) == 2 && list(2).propeller == "APC_8x6E" && list(1).propeller == settings.configs.propeller, "Configurations not paired by index");
c.motor = c.motor(1);
threw = false;
try
    EnduranceSim.split(c);
catch
    threw = true;
end
assert(threw, "Mismatched config arrays should be rejected");

%% Full run finishes and its trace checks out
settings = simSettings();
settings.flagCalcTrace = true;
list = EnduranceSim.split(settings.configs);
traceFile = string(tempname) + ".txt";
thisSim = EnduranceSim(settings, list(1), traceFile);
trace = readlines(traceFile);
delete(traceFile);
assert(~any(contains(trace, "CHECK:")), "Calculation trace has lines marked CHECK");
for cr = thisSim.results.caseResults
    missions = thisSim.results.EUsable / cr.power.ERequired;
    assert(isfinite(missions) && missions > 0, cr.name + ": missions per charge isn't a positive number");
end
assert(contains(thisSim.report, "Endurance Estimate"), "Report is missing the endurance section");
