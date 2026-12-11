% For debugging various tools in this software suite
addpath(fullfile(fileparts(mfilename("fullpath")), "src"));
airfoilConfigName = "e193r3";
motorConfigName = "Cobra_C3510_16";
propellerConfigName = "APC_8x6E";
ESCConfigName = "Aerostar_RVS_G2_30A";

airfoil = Airfoil(airfoilConfigName);
motorPropAssy = MotorPropAssy(motorConfigName, propellerConfigName);
esc = ESC(ESCConfigName);

%% PerformanceUtils demo
% Placeholder inputs, swap in real values (SI units: m/s, N, s)
v = 33.43 / 3.281;                 % airspeed, m/s
TReq = 3.16 / 0.224809;               % total required thrust across both motors, N (e.g. drag at v)
numMotors = 2;
thrustLossFraction = 0.2; % installed thrust losses, fraction

% First battery config the assembly supports (e.g. "Battery3S")
bc = string(fieldnames(motorPropAssy.perfData));
bc = bc(1);

% 1) Steady operating point: what RPM/throttle/current does this take?
cruise = PerformanceUtils.powerState(motorPropAssy, bc, v, TReq, esc, ...
    numMotors = numMotors, thrustLossFraction = thrustLossFraction);
if cruise.feasible
    fprintf("RPM %.0f, throttle %.1f%%, battery power %.1f W, battery current %.2f A\n", ...
        cruise.RPM, cruise.throttle * 100, cruise.PBattery, cruise.IBattery);
    if ~cruise.withinCurrentLimits
        fprintf("Warning: motor current %.1f A exceeds motor or ESC limit\n", cruise.IMotor);
    end
else
    fprintf("Operating point not reachable (thrust outside prop table range or throttle > 100%%)\n");
end

% 2) Energy over a ConOps phase. Each entry in P is one mode or load, and
%    fraction is the share of the phase it's active. Entries are independent.
%    Here: a 5 min phase, 80% at the cruise point above, plus an always-on
%    receiver (0.5 W placeholder) and servos active 20% of the time (3 W placeholder).
P = [cruise.PBattery; 0.5; 3];
fraction = [0.8; 1; 0.2];
duration = 5 * 60; % s
[energyWh, PAvg, PPeak] = PerformanceUtils.phaseEnergy(P, fraction, duration);
fprintf("Phase energy %.2f Wh, average power %.1f W, peak power %.1f W\n", energyWh, PAvg, PPeak);