function results = simulateConfiguration(settings, configs, calcTraceFile)
% Analyzes one configuration of components: sizes the propulsion and power
% system of an electric RC aircraft and estimates how much of a mission one
% battery charge covers. It builds the aircraft from the configs named in
% configs, runs every flight mode with and without payload, and prints the
% battery power each one draws. Called by EnduranceSim, which records what
% it prints. Run runEnduranceSim.m rather than calling this directly.
%
% Arguments
%   1) settings = struct from simSettings.m (aircraft, mission, flags)
%   2) configs = one configuration's config names, as EnduranceSim.split
%       makes from settings.configs
%   3) calcTraceFile = file to write the calculation trace to (used only
%       with settings.flagCalcTrace)
%
% Workflow (each step is a %% section below)
%   1) Inputs: unpacks the settings, converts units, and prints them
%   2) Read configs: loads each component from config/, calibrates the
%       powertrain to its bench test, and totals the takeoff weight
%   3) Parse data: thrust losses, and one AeroModel per entry in aeroCases
%   4) Envelope: thrust and power available vs required over speed and
%       RPM, for every aero model and weight case
%   5) Surface plots of excess thrust and power (optional,
%       flagMakeExcessSurfPlots)
%   6) Flight modes, each giving speed, thrust and battery power:
%        i) Takeoff      ii) Climb      iii) Cruise      iv) Max speed
%        v) Turning      vi) Descent    vii) Landing
%   7) Mission energy: first combines the payload and no-payload cases
%       into the payload drop mission (the main case), then gives each
%       case's propulsion energy by mode, plus the receiver and
%       servos, and checks against battery capacity and current
%   8) Bonus characteristics: best glide, min sink, and max thrust
%       (static and at stall speed)
%   9) Endurance: mission time and missions per charge, with the design
%       factor, from the energy usable above the reserve
%   Calculation trace (optional, flagCalcTrace): every equation, with its
%       values subbed in, written to calcTraceFile
%   Returns the results struct (case results, weights, components)
% -------------------------------------------------------------------------
% Dependencies
%   1) src/: Airfoil.m, Motor.m, Propeller.m, MotorPropAssy.m, ESC.m,
%       Receiver.m, Battery.m, Servo.m, WingBody.m, AeroModel.m,
%       PerformanceUtils.m, GetConfigData.m
%   2) config/: one *Configs.txt file per component type
%   3) data/: tabulated (motor, propeller) and simulated (airfoil,
%       wing-body) data that the configs point to
%   4) trace/: CalcTrace.m and the trace*.m scripts (only with
%       flagCalcTrace). They run in this function's workspace
% -------------------------------------------------------------------------
% Assumptions
%   1) Some geometry values are estimates: b, S, WAirframe, and e
%       (Oswald efficiency factor)
%   2) Air density is constant at the operating altitude (all operating
%       altitudes are low and close to each other, <= ~600 ft)
%   3) One configuration per call: 1 airfoil, 1 motor, 1 propeller, 1 ESC,
%       1 battery, and only the first battery configuration (e.g. 3S) the
%       motor and prop support
%   4) 2 motors, 1 ESC per motor, 1 propeller per motor, same airfoil for
%       the entire vehicle
%   5) WAirframe includes the payload but no prop or power system
%       component. Component weights come from their configs
%   6) Every mode except the takeoff roll is steady: thrust balances drag
%       (plus the weight component in climb and descent) at constant speed
%   7) The motor model runs at nominal battery voltage, 3.7 V per cell
%   8) With flagCalibratePowertrain, the motor's bench test is taken as
%       measured at the ESC input, so ESC losses are inside the fit
%   9) Receiver and servo power is charged as a constant average over the
%       whole mission. The receiver draws I_operating the entire time (it
%       has no duty cycle). Each servo averages stall current for its duty
%       cycle (the fraction of the mission it's under load) and no-load
%       current the rest. When those loads happen isn't modeled, so the
%       energy total is right but the instantaneous draw isn't
%  10) The servos are powered through the receiver, which is fed by
%       numBECsToReceiver ESC BECs. The receiver itself adds no current limit
%  11) Takeoff (source [2]): liftoff at 1.1 Vstall. The ground roll has
%       constant acceleration, with thrust held at its value at 0.7 vTakeoff,
%       lift and drag at the average q (at 0.7 vTakeoff) and CLTakeoffRoll,
%       and rolling friction 0.04 (firm dirt). Rotation takes 1 s and covers
%       3 vTakeoff. The transition is a circular pull-up at 1.15 Vstall and
%       load factor 1.2, up to the steepest climb angle at or above 1.2 Vstall
%  12) Landing (source [2] sec. 17.9): approach, flare and touchdown
%       speeds are fixed multiples of Vstall. The approach is straight, from
%       hObstacleLanding at approachAngleDeg, and the flare is a circular arc
%       at load factor 1.2. Free roll lasts tFreeRoll with no deceleration.
%       Braking has constant CL (CLLandingRoll), CD and reverse thrust, and
%       is integrated exactly from touchdown speed to a stop
%  13) Payload drop: the modes are flown in the order of section 6, and
%       the drop is instant. Before it the aircraft flies as the payload
%       case, after it as the no-payload case (its own speeds and powers).
%       The mode the drop happens in is split by time
% -------------------------------------------------------------------------
% Comments
%   1) Sources are referenced as 'source [#]' or similar
%   2) Assumptions are referenced as 'assumption [#]' or similar
%   3) Inputs are in ft, lbf, oz and s. PerformanceUtils works in SI, so
%       values are converted where they're passed in
%   4) Was flightEnvelopeSizer.m, which ran one configuration as a script
% -------------------------------------------------------------------------
% Sources
%   1) http://www.braeunig.us/space/atmos.htm
%   2) Raymer, Aircraft Design: A Conceptual Approach
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github) and Adrien Hartman
% (adrienh01 on Github), partially with Claude Opus 5.5 (Medium)
% -------------------------------------------------------------------------

%% 1) Inputs, from simSettings.m
fprintf("\n<strong>---------- Manual Inputs ----------</strong>\n\n");
% Unpack the settings used below (simSettings.m says what each one is)
b = settings.b;
S = settings.S;
WAirframe = settings.WAirframe;
Wp = settings.Wp;
e = settings.e;
CD0 = settings.CD0;
numMotors = settings.numMotors;
installedThrustLosses = settings.installedThrustLosses;
flagApplyThrustLosses = settings.flagApplyThrustLosses;
flagCalibratePowertrain = settings.flagCalibratePowertrain;
flagMakeExcessSurfPlots = settings.flagMakeExcessSurfPlots;
aeroCases = settings.aeroCases;
flagRunAirfoilCases = settings.flagRunAirfoilCases;
flagRunWingBodyCases = settings.flagRunWingBodyCases;
CLmaxKnockdown = settings.CLmaxKnockdown;
minCruiseToStallRatio = settings.minCruiseToStallRatio;
operatingAltitude = settings.operatingAltitude;
durationCruise = settings.durationCruise;
durationMaxSpeed = settings.durationMaxSpeed;
durationTurning = settings.durationTurning;
tPayloadDrop = settings.tPayloadDrop;
turnBankAngleDeg = settings.turnBankAngleDeg;
nMaxStructural = settings.nMaxStructural;
flagPlotTurnRate = settings.flagPlotTurnRate;
descentAngleDeg = settings.descentAngleDeg;
descentSpeedRatio = settings.descentSpeedRatio;
hObstacleLanding = settings.hObstacleLanding;
approachAngleDeg = settings.approachAngleDeg;
approachSpeedRatio = settings.approachSpeedRatio;
flareSpeedRatio = settings.flareSpeedRatio;
touchdownSpeedRatio = settings.touchdownSpeedRatio;
tFreeRoll = settings.tFreeRoll;
muLandingRoll = settings.muLandingRoll;
CLLandingRoll = settings.CLLandingRoll;
CLTakeoffRoll = settings.CLTakeoffRoll;
flagReverseThrust = settings.flagReverseThrust;
reverseThrustFraction = settings.reverseThrustFraction;
flagDragPaddles = settings.flagDragPaddles;
flagDragPaddlesOnApproach = settings.flagDragPaddlesOnApproach;
SDragPaddles = settings.SDragPaddles;
CDPaddleFlat = settings.CDPaddleFlat;
dCLDragPaddles = settings.dCLDragPaddles;
DF = settings.DF;
finalChargePct = settings.finalChargePct;
VServos = settings.VServos;
etaBEC = settings.etaBEC;
numBECsToReceiver = settings.numBECsToReceiver;
flagCalcTrace = settings.flagCalcTrace;
rho = settings.rho;

% Unit conversions: b from in to ft, Wp from oz to lbf
b = b / 12;
Wp = Wp / 16;
% Aspect ratio
AR = b^2 / S;
% Geometry in one struct, the form AeroModel and PerformanceUtils take it in
geom.b = b;
geom.S = S;
geom.Wp = Wp;
geom.e = e;
geom.AR = AR;
geom.CD0 = CD0;
% SI copy for AeroModel and PerformanceUtils, which work in SI. W and W0
% are added to both structs in section 2, once component weights are known
ft_per_m = PerformanceUtils.ft_per_m;   % ft/m
N_per_lbf = PerformanceUtils.N_per_lbf; % N/lbf
geom_SI = geom;
geom_SI.b = geom.b ./ ft_per_m;
geom_SI.S = geom.S ./ ft_per_m.^2;
geom_SI.Wp = geom.Wp .* N_per_lbf;

% Keep the aero cases whose group is turned on
isSimCase = [aeroCases.liftSource] == "wingBody" | startsWith([aeroCases.dragSource], "wingBody");
aeroCases = aeroCases((flagRunAirfoilCases & ~isSimCase) | (flagRunWingBodyCases & isSimCase));
if isempty(aeroCases)
    error("No aero cases enabled: check the flags and the commented-out aeroCases entries");
end
% Drag paddles' change in CD, based on the planform area
dCDDragPaddles = CDPaddleFlat * SDragPaddles / S;

% Print the inputs
fprintf("\tb = %.2f ft\n" + ...
        "\tS = %.2f ft^2\n" + ...
        "\tAR auto-calculated as %.2f\n" + ...
        "\tWp = %.2f lbf\n" + ...
        "\tWAirframe = %.1f oz\n" + ...
        "\te = %.2f\n" + ...
        "\tCD0 = %.3f\n" + ...
        "\tnumMotors = %d\n" + ...
        "\tinstalledThrustLosses = %d %%\n" + ...
        "\tflagApplyThrustLosses = %d\n" + ...
        "\tflagMakeExcessSurfPlots = %d\n" + ...
        "\trho (of air) = %f slug/ft^3\n", b, S, AR, Wp, WAirframe, e, CD0, numMotors, installedThrustLosses, flagApplyThrustLosses, flagMakeExcessSurfPlots, rho);
fprintf("\toperatingAltitude = %.1f ft\n" + ...
        "\tminCruiseToStallRatio = %.2f\n" + ...
        "\tdurationCruise = %.0f s\n" + ...
        "\tdurationMaxSpeed = %.0f s\n" + ...
        "\tdurationTurning = %.0f s, turnBankAngleDeg = %.1f deg\n" + ...
        "\tnMaxStructural = %.2f\n" + ...
        "\tflagPlotTurnRate = %d\n" + ...
        "\tdescentAngleDeg = %.1f deg, descentSpeedRatio = %.2f\n" + ...
        "\thObstacleLanding = %.1f ft, approachAngleDeg = %.1f deg\n" + ...
        "\tapproachSpeedRatio = %.2f, flareSpeedRatio = %.2f, touchdownSpeedRatio = %.2f\n" + ...
        "\ttFreeRoll = %.1f s, muLandingRoll = %.3f, CLLandingRoll = %.2f, CLTakeoffRoll = %.2f\n" + ...
        "\tflagReverseThrust = %d (reverseThrustFraction = %.2f)\n" + ...
        "\tflagDragPaddles = %d (on approach: %d), dCDDragPaddles = %.4f, dCLDragPaddles = %.3f\n" + ...
        "\tDF = %.2f\n" + ...
        "\tfinalChargePct = %.0f %%\n" + ...
        "\tVServos = %.1f V\n" + ...
        "\tetaBEC = %.2f\n", operatingAltitude, minCruiseToStallRatio, durationCruise, durationMaxSpeed, durationTurning, turnBankAngleDeg, nMaxStructural, flagPlotTurnRate, descentAngleDeg, descentSpeedRatio, hObstacleLanding, approachAngleDeg, approachSpeedRatio, flareSpeedRatio, touchdownSpeedRatio, tFreeRoll, muLandingRoll, CLLandingRoll, CLTakeoffRoll, flagReverseThrust, reverseThrustFraction, flagDragPaddles, flagDragPaddlesOnApproach, dCDDragPaddles, dCLDragPaddles, DF, finalChargePct, VServos, etaBEC);
fprintf("\ttPayloadDrop = %.0f s\n", tPayloadDrop);

%% 2) Read in data from configs
fprintf("\n<strong>---------- Config Data Read-In ----------</strong>\n\n");
% Components of this configuration (simSettings.m, settings.configs)
airfoilConfigName = configs.airfoil;
motorConfigName = configs.motor;
propellerConfigName = configs.propeller;
ESCConfigName = configs.ESC;
wingBodyConfigName = configs.wingBody; % only read if an aeroCases entry uses it
receiverConfigName = configs.receiver;
batteryConfigName = configs.battery;
% Servo configs, in the same order as servoCounts and servoDutyCycles
servoConfigNames = configs.servos;
servoCounts = configs.servoCounts;
servoDutyCycles = configs.servoDutyCycles;
% Print which configs are read
fprintf("Read airfoil config data for:\n\t");
disp(airfoilConfigName);
fprintf("Read motor config data for:\n\t");
disp(motorConfigName);
fprintf("Read propeller config data for:\n\t");
disp(propellerConfigName);
fprintf("Read ESC config data for:\n\t");
disp(ESCConfigName);
fprintf("Read receiver config data for:\n\t");
disp(receiverConfigName);
fprintf("Read battery config data for:\n\t");
disp(batteryConfigName);
fprintf("Read servo config data for:\n\t");
disp(servoConfigNames);
% Build each component from its config
if numel(servoConfigNames) ~= numel(servoCounts) || numel(servoConfigNames) ~= numel(servoDutyCycles)
    error("servoConfigNames, servoCounts, and servoDutyCycles must all have the same number of entries");
end
airfoil = Airfoil(airfoilConfigName);
motorPropAssy = MotorPropAssy(motorConfigName, propellerConfigName);
esc = ESC(ESCConfigName);
if flagCalibratePowertrain
    motorPropAssy = motorPropAssy.calibratePowertrain();
    calConfigs = string(fieldnames(motorPropAssy.perfData));
    for k = 1:numel(calConfigs)
        cal = motorPropAssy.perfData.(calConfigs(k)).calibration;
        fprintf("Powertrain (ESC to prop) calibrated to bench test (%s): REff = %.4f ohm (motor config R %.4f), IoEff = %.2f A (motor config Io %.2f)\n", ...
            calConfigs(k), cal.REff, motorPropAssy.motor.R, cal.IoEff, motorPropAssy.motor.I_o);
    end
    clear calConfigs cal k
else
    fprintf("Powertrain not calibrated, using config R and I_o with ESC efficiency %.2f\n", esc.eta);
end
receiver = Receiver(receiverConfigName);
battery = Battery(batteryConfigName);
servos = Servo(servoConfigNames, servoDutyCycles);
% Only read the wing-body data if some aero case uses it
usesWingBody = any([aeroCases.liftSource] == "wingBody") || any(startsWith([aeroCases.dragSource], "wingBody"));
if usesWingBody
    fprintf("Read wing-body config data for:\n\t");
    disp(wingBodyConfigName);
    wingBody = WingBody(wingBodyConfigName);
else
    wingBody = [];
end

% Takeoff weight: airframe plus every prop and power system component.
% Everything from here on uses these totals
kgToOz = 35.274; % oz/kg
WServosKg = sum(servoCounts(:) .* [servos.W]'); % kg
WPowerPlant = ((motorPropAssy.W + esc.W) * numMotors + WServosKg + receiver.W + battery.W) * kgToOz; % oz
if ~isfinite(WPowerPlant)
    error("A component config is missing its weight, W");
end
W = (WAirframe + WPowerPlant) / 16; % lbf, with payload
W0 = W - Wp; % lbf, without payload
geom.W = W;
geom.W0 = W0;
geom_SI.W = W * N_per_lbf;
geom_SI.W0 = W0 * N_per_lbf;
% Weight breakdown, oz
fprintf("\n<strong>Weight Breakdown</strong>\n");
fprintf("  %-28s %8.2f oz\n", "Airframe (with payload)", WAirframe);
fprintf("  %-28s %8.2f oz\n", sprintf("Motors and props (x%d)", numMotors), motorPropAssy.W * numMotors * kgToOz);
fprintf("  %-28s %8.2f oz\n", sprintf("ESCs (x%d)", numMotors), esc.W * numMotors * kgToOz);
fprintf("  %-28s %8.2f oz\n", "Battery", battery.W * kgToOz);
fprintf("  %-28s %8.2f oz\n", "Receiver", receiver.W * kgToOz);
fprintf("  %-28s %8.2f oz\n", sprintf("Servos (%d)", sum(servoCounts)), WServosKg * kgToOz);
fprintf("  %-28s %8.2f oz\n", "Prop and power system", WPowerPlant);
fprintf("  %-28s %8.2f oz (%.2f lbf)\n", "Takeoff weight", W * 16, W);
fprintf("  %-28s %8.2f oz (%.2f lbf)\n", "Without payload", W0 * 16, W0);

%% 3) Parse/clean data
fprintf("\n<strong>Parsing Data...</strong>\n\n");
% Thrust losses, percent to fraction
installedThrustLosses = installedThrustLosses / 100;
fprintf("\n<strong>Checking whether to apply thrust losses...</strong>\n\n");
if flagApplyThrustLosses
    disp("Thrust loss application flag enabled, applying thrust losses");
    totalThrustLosses = installedThrustLosses;
else
    disp("Thrust loss application flag disabled, skipping thrust loss application");
    totalThrustLosses = 0;
end

% One AeroModel per entry in aeroCases (section 1). Only e, AR, and CD0 are
% taken from geom_SI here, weight and area are set per case in section 4
aeroModels = cell(1, numel(aeroCases));
for ia = 1:numel(aeroCases)
    aeroModels{ia} = AeroModel(geom_SI, ...
        liftSource = aeroCases(ia).liftSource, ...
        dragSource = aeroCases(ia).dragSource, ...
        airfoil = airfoil, ...
        wingBody = wingBody, ...
        CLmaxKnockdown = CLmaxKnockdown);
end

% Print each component and aero model
fprintf("\n<strong>Data Parsed</strong>\n\n");
disp(airfoil);
disp(motorPropAssy);
disp(esc);
disp(receiver);
disp(battery);
disp(servos);
if usesWingBody
    disp(wingBody);
end
for ia = 1:numel(aeroModels)
    disp(aeroModels{ia});
end

if flagCalcTrace
    traceInputs;
end

%% 4) Excess Thrust and Power Envelope Analysis
fprintf("\n<strong>---------- Excess Thrust and Power Envelope Analysis ----------</strong>\n\n");
% Weight enters through stall speed (the lower bound of the speed sweep) and
% the required side (CL, trim angle of attack, CD, drag). The aero model sets
% CLmax (so stall speed) and the alpha and CD for each CL. Thrust and power
% available (T, P, Pe vs v and RPM) don't depend on payload. Each case below
% runs the same PerformanceUtils steps for one aero model and one weight.
% PerformanceUtils works in SI, so convert here. These are the same
% conversion factors used elsewhere in this script
S_SI = S / ft_per_m^2;                % ft^2 to m^2
rho_SI = rho * N_per_lbf * ft_per_m^4;  % slug/ft^3 to kg/m^3
bcs = string(fieldnames(motorPropAssy.perfData)); % battery configs, e.g. Battery3S
for bc = bcs
    fprintf("Max RPM of propeller %s with motor %s for battery config %s is %d RPM\n", motorPropAssy.propeller.name, motorPropAssy.motor.name, erase(bc, "Battery"), motorPropAssy.perfData.(bc).RPMmax);
end
vCount = 20; % number of speeds to sweep through
flagJustCheckFirstBC = true; % only the first battery config is analyzed so far
if ~flagJustCheckFirstBC
    error("Analysis of motorPropAssy objects with multiple valid battery configurations (e.g 3S, 4S, etc.) not yet implemented\n");
end
bc = bcs(1);

% Weight cases, in lbf. Add entries to run more
weightCases = struct("name", {"Payload throughout", "No payload throughout"}, "W", {W, W0});
% One flat list of results, one entry per aero model x weight case
caseResults = struct("name", {}, "aero", {}, "W", {}, "vStall", {}, "available", {}, "req", {}, "excess", {});
ir = 0;
for ia = 1:numel(aeroModels)
    aero = aeroModels{ia};
    for iw = 1:numel(weightCases)
        ir = ir + 1;
        % Weight cases are in lbf, PerformanceUtils works in N
        W_SI = weightCases(iw).W * N_per_lbf; % lbf to N
        caseResults(ir).name = aero.label + " | " + weightCases(iw).name;
        caseResults(ir).weightCase = weightCases(iw).name;
        caseResults(ir).aeroIndex = ia;
        caseResults(ir).isDropCase = false;
        fprintf("\n========== %s ==========\n", caseResults(ir).name);
        fprintf("Max CL is %.4f\n", aero.CLmax);
        caseResults(ir).aero = aero;
        caseResults(ir).W = W_SI;
        % Stall speed: where lift at CLmax equals weight
        caseResults(ir).vStall = PerformanceUtils.stallSpeed(W_SI, rho_SI, S_SI, aero.CLmax); % m/s
        % Thrust available and power available, from vStall through vPropMax
        % for each RPM block. Each column is a different RPM, first column
        % lowest, last highest
        caseResults(ir).available = PerformanceUtils.thrustPowerAvailable(motorPropAssy, bc, caseResults(ir).vStall, vCount, ...
            numMotors = numMotors, thrustLossFraction = totalThrustLosses);
        % Thrust required (drag) and power required at those speeds
        geomCase = geom_SI;
        geomCase.W = W_SI;
        caseResults(ir).req = PerformanceUtils.thrustPowerRequired(caseResults(ir).available.v, geomCase, rho_SI, aero);
        % Excess thrust and power, negative values set to 0
        caseResults(ir).excess = PerformanceUtils.excessThrustPower(caseResults(ir).available, caseResults(ir).req);
        % Report RPM blocks. vPropMax doesn't depend on weight or aero, so only print it once
        for R = 1:numel(caseResults(ir).available.RPM)
            if ir == 1
                fprintf("Max propeller airspeed is %.2f ft/s for %d RPM\n", caseResults(ir).available.vPropMax(R) * ft_per_m, caseResults(ir).available.RPM(R));
            end
            % Blocks whose max speed is below stall speed are skipped
            if ~caseResults(ir).available.valid(R)
                warning("Stall speed %.2f ft/s was greater than max propeller speed %.2f ft/s for %d RPM (%s): ignoring data\n", caseResults(ir).vStall * ft_per_m, caseResults(ir).available.vPropMax(R) * ft_per_m, caseResults(ir).available.RPM(R), caseResults(ir).name);
            end
        end
    end
end

%% 5) Surfplots for T and P, available and required, vs v and RPM
% Only with flagMakeExcessSurfPlots (section 1)
fprintf("\n<strong>Checking whether to make excess T and P surfplots...</strong>\n\n");
if flagMakeExcessSurfPlots
    PerformanceUtils.plotExcess(caseResults, speedUnit = "ft/s");
    disp("Surfplot gen. flag enabled, plots made");
else
    disp("Surfplot gen. flag disabled, plots skipped");
end

%% 6) Propulsion System Operation Mode Calcs.
fprintf("\n<strong>---------- Propulsion System Operation Mode Calcs. ----------</strong>\n\n");
for ir = 1:numel(caseResults)
    thisWeightCaseName = caseResults(ir).name;
    W_SI = caseResults(ir).W; % N
    W_lbf = W_SI / N_per_lbf; % lbf
    aero = caseResults(ir).aero;
    CLMax = aero.CLmax;
    % The mode analyses below work in ft, lbf and s (thrust arrays in N,
    % power in W). Unpack this case's results into those units, keeping only
    % the RPM blocks whose speed range reaches stall speed
    propResults = caseResults(ir);
    maskValidRPM = propResults.available.valid;
    vStall = propResults.vStall * ft_per_m; % ft/s
    RPMArray = propResults.available.RPM(:);
    RPMArray = RPMArray(maskValidRPM);
    vPropMaxArray = propResults.available.vPropMax(maskValidRPM) * ft_per_m; % ft/s
    vArray = propResults.available.v(:, maskValidRPM) * ft_per_m; % ft/s
    TAArray = propResults.available.T(:, maskValidRPM); % N
    PShaftArray = propResults.available.PShaft(:, maskValidRPM); % W
    PeArray = propResults.available.Pe(:, maskValidRPM);
    PAArray = propResults.available.PA(:, maskValidRPM); % W
    qArray = propResults.req.q(:, maskValidRPM) / (N_per_lbf * ft_per_m^2); % Pa to lbf/ft^2
    CLArray = propResults.req.CL(:, maskValidRPM);
    alphaTrimArray = propResults.req.alphaTrim(:, maskValidRPM); % rad
    CDArray = propResults.req.CD(:, maskValidRPM);
    DArray = propResults.req.D(:, maskValidRPM); % N
    TRArray = propResults.req.TR(:, maskValidRPM); % N
    PRArray = propResults.req.PR(:, maskValidRPM); % W
    TExcessArray = propResults.excess.T(:, maskValidRPM); % N
    PExcessArray = propResults.excess.P(:, maskValidRPM); % W
    % Case header, printed once for all the mode analyses below
    fprintf("\n========== %s ==========\n", thisWeightCaseName);
    g0 = 32.174; % ft/s^2
    % Stand-in power state for modes that can't be analyzed (e.g. no climb possible)
    PStateNone = struct("feasible", false, "PBattery", NaN, "IBattery", NaN);

    %% Best-climb condition, shared by the transition (6i) and the climb (6ii)
    % Full-thrust climb at the speed with the steepest climb angle, kept at
    % or above 1.2 Vstall. Flight path angle at each (v, RPM) point comes
    % from the excess thrust
    vClimbMin = 1.2 .* vStall; % ft/s
    gammay = asin(max(min(TExcessArray ./ W_SI, 1), -1)); % rad
    gammay(isnan(TExcessArray)) = NaN;
    gammayMasked = gammay;
    gammayMasked(vArray < vClimbMin) = NaN;
    [gammayClimb, idxClimb] = max(gammayMasked(:), [], "omitnan");
    flagCanClimb = ~isnan(gammayClimb) && gammayClimb > 0;

    %% 6i) Takeoff Speed & Thrust Analysis
    fprintf("\n<strong>Takeoff Analysis</strong>\n");
    % Liftoff at 1.1 Vstall (source [2])
    vTakeoff = vStall * 1.1; % ft/s
    % Rolling friction on firm dirt (source [2])
    muGroundroll = 0.04; % ground-roll friction coefficient
    % Rotation distance SR = 3 vTakeoff (source [2]). That's the ground
    % covered in 3 s at takeoff speed, but tRotation below is 1 s
    SR = 3 * abs(vTakeoff); % ft  (rotation-segment distance)
    tRotation = 1; % s

    % Lift and drag during the roll are at the aircraft's ground attitude,
    % not at liftoff (source [2])
    CLTakeoff = CLTakeoffRoll;
    CDTakeoff = aero.CDofCL(CLTakeoff);

    % Average dynamic pressure at ~0.7 Vto (standard conceptual-design practice)
    qAvgGroundroll = 0.5 .* rho .* (0.7 .* vTakeoff).^2; % lbf/ft^2

    % Max thrust the propulsion system can deliver at that same 0.7 Vto,
    % lowered if needed until the power state is feasible
    PStateTakeoff = PerformanceUtils.maxThrustState(motorPropAssy, bc, ...
        0.7 .* vTakeoff ./ ft_per_m, esc, ...
        numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    TGroundroll = PStateTakeoff.TUsed ./ N_per_lbf; % lbf (total, both motors)

    TW = TGroundroll ./ W_lbf; % T/W in consistent force units (lbf)
    % Ground roll acceleration over g, with thrust and friction constant and
    % the aero forces at the average q (source [2])
    KA = TW - muGroundroll - (CDTakeoff - muGroundroll .* CLTakeoff) .* (qAvgGroundroll .* S ./ W_lbf);
    accelGroundroll = KA .* g0; % ft/s^2
    if accelGroundroll > 0
        distGroundroll = vTakeoff.^2 ./ (2 .* accelGroundroll) + SR; % ft (0 -> Vto, plus rotation)
        tGroundroll = vTakeoff ./ accelGroundroll; % s   (acceleration segment)
    else
        warning("Aircraft can't accelerate to takeoff speed (%s)", thisWeightCaseName);
        distGroundroll = NaN;
        tGroundroll = NaN;
    end

    % Transition: pull-up from liftoff into the climb flight path angle
    % (6ii), no obstacle clearance segment. Source [2]: Vtransition =
    % 1.15 Vstall, load factor 1.2
    vTransition = 1.15 .* vStall; % ft/s
    if flagCanClimb
        RTransition = vTransition.^2 ./ (0.2 .* g0); % ft, pull-up radius
        hTransition = RTransition .* (1 - cos(gammayClimb)); % ft, height gained
        sTransition = RTransition .* sin(gammayClimb); % ft, distance covered
        tTransition = RTransition .* gammayClimb ./ vTransition; % s
    else
        hTransition = 0;
        sTransition = 0;
        tTransition = 0;
    end

    distTakeoff = distGroundroll + sTransition; % ft
    % Takeoff mode lasts through the end of the transition
    tTakeoff = tGroundroll + tRotation + tTransition; % s

    fprintf("  vTakeoff          = %.2f ft/s (%.2f x Vstall)\n", vTakeoff, vTakeoff / vStall);
    fprintf("  Thrust            = %.3f lbf (at 0.7 vTakeoff)\n", TGroundroll);
    fprintf("  Takeoff distance  = %.1f ft (ground roll + rotation %.1f ft, transition %.1f ft)\n", distTakeoff, distGroundroll, sTransition);
    fprintf("  tTakeoff          = %.2f s (ground roll %.2f s, rotation %.2f s, transition %.2f s)\n", tTakeoff, tGroundroll, tRotation, tTransition);
    fprintf("  Transition gains %.1f ft of height\n", hTransition);
    PerformanceUtils.printPowerState(PStateTakeoff, motorPropAssy.motor, esc, battery);

    %% 6ii) Climb Speed & Thrust Analysis
    fprintf("\n<strong>Climb Analysis</strong>\n");
    tClimb = NaN; % s
    PStateClimb = PStateNone;
    if flagCanClimb
        vClimb = vArray(idxClimb); % ft/s
        % Thrust available at that point, which is drag plus the thrust for
        % the climb angle. Lowered if the propulsion system can't give it
        PStateClimb = PerformanceUtils.feasibleState(motorPropAssy, bc, ...
            vClimb ./ ft_per_m, TAArray(idxClimb), esc, ...
            numMotors = numMotors, thrustLossFraction = totalThrustLosses);
        % Climb angle that the thrust actually delivered gives
        gammayClimbActual = asin(max(min((PStateClimb.TUsed - TRArray(idxClimb)) ./ W_SI, 1), -1)); % rad
        rateOfClimb = vClimb .* sin(gammayClimbActual); % ft/s
        hClimb = max(operatingAltitude - hTransition, 0); % ft
        if hTransition >= operatingAltitude
            warning("Transition already reaches operating altitude %.1f ft (%s), climb time is 0", operatingAltitude, thisWeightCaseName);
        end
        if rateOfClimb > 0
            tClimb = hClimb ./ rateOfClimb; % s
        end
        fprintf("  vClimb            = %.2f ft/s (%.2f x Vstall)\n", vClimb, vClimb / vStall);
        fprintf("  Climb angle       = %.2f deg\n", gammayClimbActual * 180 / pi);
        fprintf("  Angle of attack   = %.2f deg\n", alphaTrimArray(idxClimb) * 180 / pi);
        fprintf("  CL                = %.3f\n", CLArray(idxClimb));
        fprintf("  Rate of climb     = %.2f ft/s (%.0f ft/min)\n", rateOfClimb, rateOfClimb * 60);
        fprintf("  Thrust            = %.3f lbf\n", PStateClimb.TUsed / N_per_lbf);
        fprintf("  Climb height      = %.1f ft (operating altitude %.1f ft, minus %.1f ft from the transition)\n", hClimb, operatingAltitude, hTransition);
        fprintf("  tClimb            = %.2f s\n", tClimb);
        PerformanceUtils.printPowerState(PStateClimb, motorPropAssy.motor, esc, battery);
    else
        warning("No excess thrust to climb at or above 1.2 Vstall (%s)", thisWeightCaseName);
        fprintf("  Can't climb, climb time and energy are NaN\n");
    end

    %% 6iii) Cruise Speed & Thrust Analysis
    fprintf("\n<strong>Cruise Analysis</strong>\n");
    % Cruise is level, unaccelerated flight, so thrust equals drag. Max L/D
    % needs the least thrust
    bestLD = aero.bestLD();
    if bestLD.atStallLimit
        warning("Max L/D for aero model (%s) is at CLmax, so unclamped cruise is at stall speed (%s)", aero.label, thisWeightCaseName);
    end
    % Cruise speed at max L/D, before applying the minimum cruise/stall ratio
    vCruiseUnclamped = sqrt(W_lbf * 2 / rho / bestLD.CL / S); % ft/s
    % Candidate speeds, in order of preference. If max L/D cruise is below
    % minCruiseToStallRatio * vStall, try that speed first, then fall back
    % to the unclamped speed
    vCandidates = vCruiseUnclamped;
    if vCruiseUnclamped < minCruiseToStallRatio * vStall
        vCandidates = [minCruiseToStallRatio * vStall, vCruiseUnclamped];
    end
    for vTry = vCandidates
        % Level flight at vTry: CL from L = W, then drag from the aero model
        CLCruise = W_lbf * 2 / rho / vTry^2 / S;
        CDCruise = aero.CDofCL(CLCruise);
        qCruise = 0.5 .* rho .* vTry.^2;
        TCruise = CDCruise .* qCruise .* S; % lbf
        % One motorPropAssy and battery config (assumption 3)
        PStateCruise = PerformanceUtils.powerState(motorPropAssy, bc, vTry / ft_per_m, TCruise * N_per_lbf, esc, numMotors = numMotors, thrustLossFraction = totalThrustLosses);
        if PStateCruise.feasible
            break;
        end
        if vTry ~= vCandidates(end)
            warning("Cruise at %.2f ft/s (%.2f x Vstall) is outside the propulsion system's capability (%s), trying unclamped max L/D cruise speed %.2f ft/s", vTry, vTry / vStall, thisWeightCaseName, vCruiseUnclamped);
        else
            error("Cruise at %.2f ft/s (%.2f x Vstall) is outside the propulsion system's capability (%s), and so is every fallback speed tried", vTry, vTry / vStall, thisWeightCaseName);
        end
    end
    vCruise = vTry; % ft/s
    alphaCruise = aero.alphaOfCL(CLCruise); % rad
    LDCruise = CLCruise / CDCruise;
    cruiseToStallRatio = vCruise ./ vStall;
    if vCruise ~= vCruiseUnclamped
        fprintf("Cruise speed raised from %.2f ft/s (%.3f x Vstall, max L/D) to %.2f ft/s to meet minCruiseToStallRatio = %.2f\n", vCruiseUnclamped, vCruiseUnclamped / vStall, vCruise, minCruiseToStallRatio);
    elseif vCruiseUnclamped < minCruiseToStallRatio * vStall
        fprintf("Cruise speed could not be raised to meet minCruiseToStallRatio = %.2f, using max L/D speed\n", minCruiseToStallRatio);
    end
    fprintf("  Angle of attack   = %.2f deg\n" + ...
            "  CL                = %.4f\n" + ...
            "  L/D               = %.2f (max %.2f)\n" + ...
            "  Cruise speed      = %.2f ft/s\n" + ...
            "  Cruise/Stall      = %.3f\n" + ...
            "  Thrust            = %.4f lbf\n" + ...
            "  durationCruise    = %.0f s\n", alphaCruise * 180 / pi, CLCruise, LDCruise, bestLD.LD, vCruise, cruiseToStallRatio, TCruise, durationCruise);
    PerformanceUtils.printPowerState(PStateCruise, motorPropAssy.motor, esc, battery);

    %% 6iv) Max Speed & Thrust Analysis
    fprintf("\n<strong>Max Speed Analysis</strong>\n");
    % Max speed is at the highest RPM, where thrust available falls to
    % thrust required. Net thrust (not clipped at 0) at each speed, then
    % interpolate where it crosses zero
    vTop = vArray(:, end); % ft/s
    TNetTop = TAArray(:, end) - TRArray(:, end); % N
    idxMax = find(TNetTop > 0, 1, "last");
    PStateMax = PStateNone;
    vMax = NaN;
    if isempty(idxMax)
        warning("Thrust available never exceeds thrust required at max RPM (%s), no max speed", thisWeightCaseName);
        fprintf("  Can't sustain level flight, max speed energy is NaN\n");
    else
        if idxMax == numel(vTop)
            vMax = vTop(end);
        else
            vMax = vTop(idxMax) + TNetTop(idxMax) ./ (TNetTop(idxMax) - TNetTop(idxMax + 1)) .* (vTop(idxMax + 1) - vTop(idxMax));
        end
        TMax = interp1(vTop, TAArray(:, end), vMax); % N, equals drag at vMax
        PStateMax = PerformanceUtils.feasibleState(motorPropAssy, bc, ...
            vMax ./ ft_per_m, TMax, esc, ...
            numMotors = numMotors, thrustLossFraction = totalThrustLosses);
        if PStateMax.feasible && PStateMax.TUsed < TMax * (1 - 1e-9)
            warning("Propulsion system can't deliver full thrust at max speed (%s), so max speed is overestimated", thisWeightCaseName);
        end
        fprintf("  Max speed         = %.2f ft/s (%.2f x Vstall) at max RPM %.0f RPM\n", vMax, vMax / vStall, RPMArray(end));
        fprintf("  Thrust            = %.2f lbf\n", TMax / N_per_lbf);
        fprintf("  durationMaxSpeed  = %.0f s\n", durationMaxSpeed);
        PerformanceUtils.printPowerState(PStateMax, motorPropAssy.motor, esc, battery);
    end

    %% 6v) Level Turn Analysis
    fprintf("\n<strong>Level Turn Analysis</strong>\n");
    % Level turn at constant speed and altitude, source [2]: load factor
    % n = 1 / cos(bank angle), turn rate = g sqrt(n^2 - 1) / V, radius =
    % V^2 / (g sqrt(n^2 - 1)). The load factor available at each speed from
    % stall to max speed has two limits:
    %   instantaneous: CLmax at low speed, nMaxStructural at high speed
    %   sustained: also limited by thrust, thrust required for n can't
    %       exceed thrust available at max RPM
    WS = W_lbf / S; % lbf/ft^2, wing loading
    if isnan(vMax)
        vTurnMax = vArray(end, end); % ft/s
    else
        vTurnMax = vMax; % ft/s
    end
    vTurn = linspace(vStall, vTurnMax, 100)'; % ft/s
    qTurn = 0.5 .* rho .* vTurn.^2; % lbf/ft^2
    nInst = max(min(qTurn .* CLMax ./ WS, nMaxStructural), 1);
    TATurn = interp1(vArray(:, end), TAArray(:, end), vTurn) ./ N_per_lbf; % lbf
    nSust = nan(size(vTurn));
    for k = 1:numel(vTurn)
        nGrid = linspace(1, nInst(k), 200)';
        DGrid = aero.CDofCL(nGrid .* W_lbf ./ (qTurn(k) .* S)) .* qTurn(k) .* S; % lbf
        if DGrid(1) <= TATurn(k)
            nSust(k) = nGrid(find(DGrid <= TATurn(k), 1, "last"));
        end
    end
    psiDotInst = g0 .* sqrt(nInst.^2 - 1) ./ vTurn .* 180 ./ pi; % deg/s
    psiDotSust = g0 .* sqrt(nSust.^2 - 1) ./ vTurn .* 180 ./ pi; % deg/s
    % Corner speed: where CLmax gives exactly the structural limit load factor
    vCorner = sqrt(2 * nMaxStructural * WS / (rho * CLMax)); % ft/s
    fprintf("  Wing loading W/S          = %.3f lbf/ft^2\n", WS);
    fprintf("  Load factor limit         = %.2f (structural)\n", nMaxStructural);
    if vCorner <= vTurnMax
        psiDotCorner = g0 * sqrt(nMaxStructural^2 - 1) / vCorner * 180 / pi; % deg/s
        RCorner = vCorner^2 / (g0 * sqrt(nMaxStructural^2 - 1)); % ft
        fprintf("  Corner speed              = %.2f ft/s (%.2f x Vstall)\n", vCorner, vCorner / vStall);
        fprintf("  At corner speed           = %.1f deg/s, radius %.1f ft, bank %.1f deg\n", psiDotCorner, RCorner, acosd(1 / nMaxStructural));
    else
        fprintf("  Corner speed %.2f ft/s is above max speed %.2f ft/s, so turns are lift-limited at every speed\n", vCorner, vTurnMax);
    end
    [psiDotSustMax, iSust] = max(psiDotSust, [], "omitnan");
    if ~isnan(psiDotSustMax)
        fprintf("  Max sustained turn rate   = %.1f deg/s at %.2f ft/s (n = %.2f, bank %.1f deg)\n", psiDotSustMax, vTurn(iSust), nSust(iSust), acosd(1 / nSust(iSust)));
    else
        fprintf("  No sustained turn possible (thrust never exceeds drag)\n");
    end
    if flagPlotTurnRate
        figTurn = figure();
        axTurn = axes(figTurn);
        hold(axTurn, "on");
        grid(axTurn, "on");
        plot(axTurn, vTurn, psiDotInst, "DisplayName", "Instantaneous");
        plot(axTurn, vTurn, psiDotSust, "DisplayName", "Sustained (thrust-limited)");
        if vCorner <= vTurnMax
            xline(axTurn, vCorner, "--", "Corner speed", "HandleVisibility", "off");
        end
        xlabel(axTurn, "Airspeed, ft/s");
        ylabel(axTurn, "Turn rate, deg/s");
        title(axTurn, thisWeightCaseName, "Interpreter", "none");
        legend(axTurn, "Location", "best");
    end

    %% Turning mode power, for section 7
    % Level turn at turnBankAngleDeg, flown at cruise speed, or faster if
    % needed to stay at 1.2x the stall speed in the turn. Thrust equals
    % the drag at the turn's higher CL
    if turnBankAngleDeg <= 0 || turnBankAngleDeg >= 90
        error("turnBankAngleDeg must be between 0 and 90 deg");
    end
    nTurning = 1 / cosd(turnBankAngleDeg); % load factor
    if nTurning > nMaxStructural
        warning("Turning load factor %.2f is over the structural limit %.2f (%s)", nTurning, nMaxStructural, thisWeightCaseName);
    end
    vTurning = max(vCruise, 1.2 * vStall * sqrt(nTurning)); % ft/s
    qTurning = 0.5 * rho * vTurning^2; % lbf/ft^2
    CLTurning = nTurning * W_lbf / (qTurning * S);
    CDTurning = aero.CDofCL(CLTurning);
    TTurning = CDTurning * qTurning * S; % lbf
    PStateTurning = PerformanceUtils.powerState(motorPropAssy, bc, vTurning / ft_per_m, TTurning * N_per_lbf, esc, numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    psiDotTurning = g0 * sqrt(nTurning^2 - 1) / vTurning * 180 / pi; % deg/s
    RTurning = vTurning^2 / (g0 * sqrt(nTurning^2 - 1)); % ft
    fprintf("  Turning mode (%.1f deg bank, n = %.2f):\n", turnBankAngleDeg, nTurning);
    fprintf("    Speed           = %.2f ft/s (%.2f x Vstall)\n", vTurning, vTurning / vStall);
    fprintf("    CL              = %.3f\n", CLTurning);
    fprintf("    Thrust          = %.3f lbf\n", TTurning);
    fprintf("    Turn rate       = %.1f deg/s, radius %.1f ft\n", psiDotTurning, RTurning);
    fprintf("    durationTurning = %.0f s\n", durationTurning);
    if PStateTurning.feasible
        PerformanceUtils.printPowerState(PStateTurning, motorPropAssy.motor, esc, battery);
    else
        warning("Turning mode is outside the propulsion system's capability (%s)", thisWeightCaseName);
    end

    %% 6vi) Descent Speed & Thrust Analysis
    fprintf("\n<strong>Descent Analysis</strong>\n");
    % Steady descent from operatingAltitude down to the obstacle height the
    % landing approach starts from (6vii), analogous to the climb. Thrust
    % needed for the commanded angle is T = D - W sin(gamma). If that is
    % negative the airframe can't descend that steeply unpowered, so it
    % glides unpowered at its own (shallower) angle instead
    if descentSpeedRatio < 1
        error("descentSpeedRatio must be at least 1 (descent below stall speed)");
    end
    vDescent = descentSpeedRatio * vStall; % ft/s
    qDescent = 0.5 .* rho .* vDescent.^2; % lbf/ft^2
    CLDescent = W_lbf / (qDescent * S);
    CDDescent = aero.CDofCL(CLDescent);
    DDescent = CDDescent * qDescent * S; % lbf
    TDescentReq = DDescent - W_lbf * sind(descentAngleDeg); % lbf
    flagDescentPowered = TDescentReq > 0;
    if flagDescentPowered
        gammaDescent = descentAngleDeg * pi / 180; % rad
        PStateDescent = PerformanceUtils.feasibleState(motorPropAssy, bc, ...
            vDescent ./ ft_per_m, TDescentReq * N_per_lbf, esc, ...
            direction = "up", stepFraction = 0.05, maxSteps = 60, ...
            numMotors = numMotors, thrustLossFraction = totalThrustLosses);
        PBatteryDescent = PStateDescent.PBattery; % W
    else
        gammaDescent = asin(min(DDescent / W_lbf, 1)); % rad
        PBatteryDescent = 0; % W, motors off
    end
    sinkRateDescent = vDescent * sin(gammaDescent); % ft/s
    hDescent = max(operatingAltitude - hObstacleLanding, 0); % ft
    if hDescent == 0
        warning("operatingAltitude %.1f ft is not above hObstacleLanding %.1f ft (%s), descent time is 0", operatingAltitude, hObstacleLanding, thisWeightCaseName);
    end
    distDescent = hDescent / tan(gammaDescent); % ft
    tDescent = hDescent / sinkRateDescent; % s
    fprintf("  vDescent          = %.2f ft/s (%.2f x Vstall)\n", vDescent, vDescent / vStall);
    fprintf("  Descent angle     = %.2f deg (asked for %.2f deg)\n", gammaDescent * 180 / pi, descentAngleDeg);
    fprintf("  CL                = %.3f\n", CLDescent);
    fprintf("  Angle of attack   = %.2f deg\n", aero.alphaOfCL(CLDescent) * 180 / pi);
    fprintf("  L/D               = %.2f\n", CLDescent / CDDescent);
    fprintf("  Sink rate         = %.2f ft/s (%.0f ft/min)\n", sinkRateDescent, sinkRateDescent * 60);
    fprintf("  Descent height    = %.1f ft\n", hDescent);
    fprintf("  Descent distance  = %.1f ft\n", distDescent);
    fprintf("  tDescent          = %.2f s\n", tDescent);
    if flagDescentPowered
        fprintf("  Thrust            = %.3f lbf\n", TDescentReq);
        PerformanceUtils.printPowerState(PStateDescent, motorPropAssy.motor, esc, battery);
    else
        fprintf("  Unpowered glide, thrust needed for %.2f deg would be negative (%.3f lbf)\n", descentAngleDeg, TDescentReq);
        fprintf("\tRPM = 0 (motors off)\n\tThrottle = 0.0 %%\n\tBattery power = 0.0 W\n\tBattery current = 0.00 A\n");
    end

    %% 6vii) Landing Speed & Thrust Analysis
    fprintf("\n<strong>Landing Analysis</strong>\n");
    % Source [2] sec. 17.9: approach from the obstacle at angle gammaA,
    % flare (circular arc, R = Vf^2 / (0.2 g)), free roll, then braking
    vApproach = approachSpeedRatio * vStall; % ft/s
    vFlare = flareSpeedRatio * vStall; % ft/s
    vTouchdown = touchdownSpeedRatio * vStall; % ft/s
    flagPaddlesApproach = flagDragPaddles && flagDragPaddlesOnApproach;

    % Approach thrust, same logic as descent: needed thrust for the angle,
    % or an unpowered glide at the airframe's own angle if that's negative
    qApproach = 0.5 .* rho .* vApproach.^2; % lbf/ft^2
    CLApproach = W_lbf / (qApproach * S);
    CDApproach = aero.CDofCL(CLApproach) + flagPaddlesApproach * dCDDragPaddles;
    DApproach = CDApproach * qApproach * S; % lbf
    TApproachReq = DApproach - W_lbf * sind(approachAngleDeg); % lbf
    flagApproachPowered = TApproachReq > 0;
    if flagApproachPowered
        gammaA = approachAngleDeg * pi / 180; % rad
        PStateApproach = PerformanceUtils.feasibleState(motorPropAssy, bc, ...
            vApproach ./ ft_per_m, TApproachReq * N_per_lbf, esc, ...
            direction = "up", stepFraction = 0.05, maxSteps = 60, ...
            numMotors = numMotors, thrustLossFraction = totalThrustLosses);
        PBatteryApproach = PStateApproach.PBattery; % W
    else
        gammaA = asin(min(DApproach / W_lbf, 1)); % rad
        PBatteryApproach = 0; % W, motors off
    end

    % Flare and approach geometry
    RFlare = vFlare.^2 ./ (0.2 .* g0); % ft
    hFlare = RFlare .* (1 - cos(gammaA)); % ft
    distFlare = RFlare .* sin(gammaA); % ft
    tFlare = RFlare .* gammaA ./ vFlare; % s
    hApproach = hObstacleLanding - hFlare; % ft
    if hApproach < 0
        warning("Flare height %.1f ft is above hObstacleLanding %.1f ft (%s), approach segment is 0", hFlare, hObstacleLanding, thisWeightCaseName);
        hApproach = 0;
    end
    distApproach = hApproach ./ tan(gammaA); % ft
    tApproach = hApproach ./ (vApproach .* sin(gammaA)); % s

    % Free roll, no deceleration
    distFreeRoll = vTouchdown * tFreeRoll; % ft

    % Braking roll. Deceleration = g (K_T + K_A V^2) with
    %   K_T = -(mu + T_reverse / W),  K_A = rho / (2 W/S) (mu CL - CD)
    % constant CL, CD and thrust, integrated from touchdown speed to 0
    CLRoll = CLLandingRoll + flagDragPaddles * dCLDragPaddles;
    CDRoll = aero.CDofCL(CLLandingRoll) + flagDragPaddles * dCDDragPaddles;
    TReverse = 0; % lbf
    PStateReverse = struct("feasible", true, "PBattery", 0);
    if flagReverseThrust
        PStateReverse = PerformanceUtils.maxThrustState(motorPropAssy, bc, ...
            0.7 .* vTouchdown ./ ft_per_m, esc, ...
            numMotors = numMotors, thrustLossFraction = totalThrustLosses);
        TReverse = reverseThrustFraction * PStateReverse.TUsed / N_per_lbf; % lbf
    end
    KTBrake = -(muLandingRoll + TReverse / W_lbf);
    KABrake = rho / (2 * WS) * (muLandingRoll * CLRoll - CDRoll);
    if KABrake < 0
        distBrake = log(KTBrake / (KTBrake + KABrake * vTouchdown^2)) / (2 * g0 * KABrake); % ft
        tBrake = atan(vTouchdown * sqrt(KABrake / KTBrake)) / (g0 * sqrt(KTBrake * KABrake)); % s
    else
        % Drag isn't helping (mu CL >= CD), constant deceleration from friction and thrust
        distBrake = vTouchdown^2 / (2 * g0 * -KTBrake); % ft
        tBrake = vTouchdown / (g0 * -KTBrake); % s
    end

    distGroundrollLanding = distFreeRoll + distBrake; % ft
    distLanding = distApproach + distFlare + distGroundrollLanding; % ft, obstacle to full stop
    tLanding = tApproach + tFlare + tFreeRoll + tBrake; % s
    % Battery power: approach thrust through approach and flare, motors off
    % in free roll, reverse thrust (if used) during braking
    [~, PAvgLanding, PPeakLanding] = PerformanceUtils.phaseEnergy( ...
        [PBatteryApproach; PStateReverse.PBattery], ...
        [(tApproach + tFlare) / tLanding; tBrake / tLanding], tLanding);

    fprintf("  vApproach         = %.2f ft/s (%.2f x Vstall)\n", vApproach, approachSpeedRatio);
    fprintf("  vFlare            = %.2f ft/s (%.2f x Vstall)\n", vFlare, flareSpeedRatio);
    fprintf("  vTouchdown        = %.2f ft/s (%.2f x Vstall)\n", vTouchdown, touchdownSpeedRatio);
    fprintf("  Approach angle    = %.2f deg (asked for %.2f deg)\n", gammaA * 180 / pi, approachAngleDeg);
    fprintf("  Approach distance = %.1f ft (from %.1f ft obstacle height to the start of the flare)\n", distApproach, hObstacleLanding);
    fprintf("  Flare distance    = %.1f ft (flare height %.1f ft)\n", distFlare, hFlare);
    fprintf("  Ground roll       = %.1f ft (free roll %.1f ft, braking %.1f ft)\n", distGroundrollLanding, distFreeRoll, distBrake);
    fprintf("  Landing distance  = %.1f ft (obstacle to full stop)\n", distLanding);
    fprintf("  tLanding          = %.2f s (approach %.2f s, flare %.2f s, free roll %.2f s, braking %.2f s)\n", tLanding, tApproach, tFlare, tFreeRoll, tBrake);
    fprintf("  Braking: mu = %.3f, CL = %.3f, CD = %.4f\n", muLandingRoll, CLRoll, CDRoll);
    fprintf("  Drag paddles: %s (approach: %s), reverse thrust: %s\n", string(flagDragPaddles), string(flagPaddlesApproach), string(flagReverseThrust));
    if flagApproachPowered
        fprintf("  Approach thrust   = %.3f lbf\n", TApproachReq);
        PerformanceUtils.printPowerState(PStateApproach, motorPropAssy.motor, esc, battery);
    else
        fprintf("  Unpowered approach, thrust needed for %.2f deg would be negative (%.3f lbf)\n", approachAngleDeg, TApproachReq);
        fprintf("\tRPM = 0 (motors off)\n\tThrottle = 0.0 %%\n\tBattery power = 0.0 W\n\tBattery current = 0.00 A\n");
    end
    if flagReverseThrust
        fprintf("  Reverse thrust    = %.3f lbf (%.2f x max forward thrust at 0.7 Vtouchdown)\n", TReverse, reverseThrustFraction);
        fprintf("  Reverse power state (assumed full throttle):\n");
        PerformanceUtils.printPowerState(PStateReverse, motorPropAssy.motor, esc, battery);
    end

    if flagCalcTrace
        traceModes;
    end

    %% Store mode results for the power consumption section (7)
    % PAvg is the time-averaged battery power of the mode, PPeak the worst
    % instantaneous battery power within it
    modeNames = ["Takeoff", "Climb", "Cruise", "Max speed", "Turning", "Descent", "Landing"];
    modeDurations = [tTakeoff, tClimb, durationCruise, durationMaxSpeed, durationTurning, tDescent, tLanding]; % s
    modePAvg = [PStateTakeoff.PBattery, PStateClimb.PBattery, PStateCruise.PBattery, PStateMax.PBattery, PStateTurning.PBattery, PBatteryDescent, PAvgLanding]; % W
    modePPeak = modePAvg;
    modePPeak(end) = PPeakLanding;
    caseResults(ir).modes = struct("name", modeNames, "duration", modeDurations, "PAvg", modePAvg, "PPeak", modePPeak);

end

%% 7) Power Consumption & Battery Energy
fprintf("\n<strong>---------- Power Consumption ----------</strong>\n\n");
% Battery power of each propulsion mode comes from the powerState of that
% mode in section 6 (back-calculated from shaft power through the motor and
% ESC losses). Here the modes are combined with the control system loads
% (receiver, servos) into energy and capacity needs
VBattery = battery.V; % V, nominal pack voltage, used to convert energy to capacity
if abs(motorPropAssy.perfData.(bc).V - VBattery) > 0.05 * VBattery
    warning("Battery %s nominal voltage %.1f V differs from the %.1f V the motor/prop data (%s) was made for", battery.name, VBattery, motorPropAssy.perfData.(bc).V, bc);
end
% Control system loads, constant through the mission
PReceiver = receiver.I_operating * esc.VBEC; % W, at the BEC voltage
fprintf("Receiver %s draws %.3f W\n", receiver.name, PReceiver);
if esc.VBEC < receiver.V_min || esc.VBEC > receiver.V_max
    warning("BEC voltage %.1f V is outside receiver %s's %.1f to %.1f V range", esc.VBEC, receiver.name, receiver.V_min, receiver.V_max);
end
PServoEach = servos.averagePower(VServos); % W, average per servo, 1 x number of servo types
for k = 1:numel(servos)
    fprintf("Servo %s: %d of them at duty cycle %.2f, %.3f W each at %.1f V\n", servos(k).name, servoCounts(k), servos(k).dutyCycle, PServoEach(k), VServos);
end
PServosTotal = sum(servoCounts(:) .* PServoEach(:)); % W
% Receiver and servos run off the ESC's BEC, so the battery supplies more
% than they use
PControls = (PReceiver + PServosTotal) / etaBEC; % W from the battery
fprintf("Control system draws %.3f W (%.3f W receiver + %.3f W servos, over BEC efficiency %.2f) from the battery\n", PControls, PReceiver, PServosTotal, etaBEC);
% Receiver rail: the servos draw from the receiver, which is fed by the
% BEC of each ESC plugged into it. Average is the draw over the mission,
% peak is every servo stalled at once, the worst case
[IStallEach, ~] = arrayfun(@(s) s.loadCurrents(VServos), servos);
IServoAvg = servos.averageCurrent(VServos);
IRailAvg = receiver.I_operating + sum(servoCounts(:) .* IServoAvg(:)); % A
IRailPeak = receiver.I_operating + sum(servoCounts(:) .* IStallEach(:)); % A
IBECTotal = numBECsToReceiver * esc.IBEC; % A
fprintf("Receiver rail draws %.2f A on average, %.2f A with every servo stalled, from %d BEC(s) rated %.1f A in total\n", IRailAvg, IRailPeak, numBECsToReceiver, IBECTotal);
if IRailAvg > IBECTotal
    warning("Average receiver rail current %.2f A is over the %.1f A the BEC(s) can supply", IRailAvg, IBECTotal);
elseif IRailPeak > IBECTotal
    warning("Receiver rail current could reach %.2f A if every servo stalls at once, over the %.1f A the BEC(s) can supply", IRailPeak, IBECTotal);
end
% Usable battery energy: the pack minus the reserve it's never taken below,
% so as not to damage it. Sections 7 and 9 both measure against this
EUsable = battery.energy * (1 - finalChargePct / 100); % Wh
% Power plant capability
fprintf("Battery can supply %.2f A (%.0f W) continuously\n", battery.IMaxContinuous, battery.PMaxContinuous);
% Power plant specific power: the continuous power the ESCs can pass (the
% bottleneck, far below the battery's rated output) over the prop and
% power system weight. Independent of payload
PESCLimit = numMotors * esc.Icont * VBattery; % W
specificPower = PESCLimit / (WPowerPlant / 16); % W/lbf
fprintf("Power plant specific power %.1f W/lbf (ESC limit %.0f W = %d x %.0f A x %.1f V, over the prop and power system's %.2f lbf)\n", specificPower, PESCLimit, numMotors, esc.Icont, VBattery, WPowerPlant / 16);

% Payload drop mission, the main case: flown with the payload until
% tPayloadDrop, then without it. The modes are flown in the order of
% section 6. The mode the drop happens in is split by the fraction of it
% flown before the drop: that part at the payload case's power, the rest
% at the no-payload case's. One drop case per aero model, listed first
if tPayloadDrop < 0
    error("tPayloadDrop must be 0 or more");
end
fprintf("\n");
dropCases = caseResults([]);
for ia = 1:numel(aeroModels)
    iP = find([caseResults.aeroIndex] == ia & [caseResults.weightCase] == "Payload throughout");
    iN = find([caseResults.aeroIndex] == ia & [caseResults.weightCase] == "No payload throughout");
    modesP = caseResults(iP).modes;
    modesN = caseResults(iN).modes;
    numModes = numel(modesP.name);
    % Fraction of each mode flown with the payload, along the payload timeline
    fDrop = zeros(1, numModes);
    tModeStart = zeros(1, numModes); % s
    tStart = 0; % s
    for k = 1:numModes
        tModeStart(k) = tStart;
        if tStart + modesP.duration(k) <= tPayloadDrop
            fDrop(k) = 1;
        elseif tStart < tPayloadDrop
            fDrop(k) = (tPayloadDrop - tStart) / modesP.duration(k);
        end
        tStart = tStart + modesP.duration(k);
    end
    % Duration, energy and peak power of each mode: the payload part plus
    % the no-payload part
    durDrop = zeros(1, numModes); % s
    EDrop = zeros(1, numModes); % Wh
    PPeakDrop = zeros(1, numModes); % W
    for k = 1:numModes
        dP = modesP.duration(k);
        dN = modesN.duration(k);
        if fDrop(k) == 1
            durDrop(k) = dP;
            EDrop(k) = modesP.PAvg(k) * dP / 3600;
            PPeakDrop(k) = modesP.PPeak(k);
        elseif fDrop(k) == 0
            durDrop(k) = dN;
            EDrop(k) = modesN.PAvg(k) * dN / 3600;
            PPeakDrop(k) = modesN.PPeak(k);
        else
            durDrop(k) = fDrop(k) * dP + (1 - fDrop(k)) * dN;
            EDrop(k) = (fDrop(k) * dP * modesP.PAvg(k) + (1 - fDrop(k)) * dN * modesN.PAvg(k)) / 3600;
            PPeakDrop(k) = max(modesP.PPeak(k), modesN.PPeak(k));
        end
    end
    PAvgDrop = EDrop ./ durDrop * 3600; % W
    PAvgDrop(durDrop == 0) = 0;
    dropCase = caseResults(iP);
    dropCase.name = caseResults(iP).aero.label + sprintf(" | Payload dropped at %.0f s", tPayloadDrop);
    dropCase.weightCase = "Payload drop";
    dropCase.isDropCase = true;
    dropCase.modes = struct("name", modesP.name, "duration", durDrop, "PAvg", PAvgDrop, "PPeak", PPeakDrop);
    dropCases(end+1) = dropCase; %#ok<AGROW>
    iSplit = find(fDrop > 0 & fDrop < 1, 1);
    if all(fDrop == 1)
        warning("tPayloadDrop %.0f s is after the mission ends (%.0f s), so the payload is never dropped (%s)", tPayloadDrop, tStart, dropCase.name);
    elseif ~isempty(iSplit)
        fprintf("%s: dropped %.1f s into %s (%.0f %% of it flown with the payload)\n", dropCase.name, tPayloadDrop - tModeStart(iSplit), modesP.name(iSplit), fDrop(iSplit) * 100);
    else
        iFirst = find(fDrop == 0, 1);
        fprintf("%s: dropped at the start of %s\n", dropCase.name, modesP.name(iFirst));
    end
    if flagCalcTrace
        traceDrop;
    end
end
caseResults = [dropCases, caseResults];

for ir = 1:numel(caseResults)
    thisWeightCaseName = caseResults(ir).name;
    W_lbf = caseResults(ir).W / N_per_lbf; % lbf
    modes = caseResults(ir).modes;
    fprintf("\n========== %s ==========\n", thisWeightCaseName);

    %% 7i) Propulsion energy by mode
    fprintf("\n<strong>Propulsion Energy by Mode</strong>\n");
    numModes = numel(modes.name);
    modeEnergy = zeros(1, numModes); % Wh
    for k = 1:numModes
        modeEnergy(k) = PerformanceUtils.phaseEnergy(modes.PAvg(k), 1, modes.duration(k));
        fprintf("  %-10s %8.1f s %8.1f W %9.3f Wh\n", modes.name(k), modes.duration(k), modes.PAvg(k), modeEnergy(k));
    end
    % Modes that couldn't be analyzed (NaN) are left out of the totals
    flagBadMode = isnan(modeEnergy);
    if any(flagBadMode)
        warning("Mode(s) %s have no valid power state (%s), left out of the totals below", strjoin(modes.name(flagBadMode), ", "), thisWeightCaseName);
    end
    tCalc = sum(modes.duration(~flagBadMode)); % s, sum of the mode durations
    EPropCalc = sum(modeEnergy(~flagBadMode)); % Wh
    PAvgPropCalc = EPropCalc / tCalc * 3600; % W
    fprintf("  %-10s %8.1f s %8.1f W %9.3f Wh\n", "Total", tCalc, PAvgPropCalc, EPropCalc);

    %% 7ii) Mission energy
    % The mission is the modes above, with the control system on throughout
    fprintf("\n<strong>Mission Energy</strong>\n");
    EControls = PControls * tCalc / 3600; % Wh
    ETotal = EPropCalc + EControls; % Wh
    PAvgTotal = ETotal / tCalc * 3600; % W
    fprintf("  %-26s %12.1f s\n", "Duration", tCalc);
    fprintf("  %-26s %12.3f Wh\n", "Propulsion energy", EPropCalc);
    fprintf("  %-26s %12.3f Wh\n", "Control system energy", EControls);
    fprintf("  %-26s %12.3f Wh\n", "Total energy", ETotal);
    fprintf("  %-26s %12.1f W\n", "Total average power", PAvgTotal);

    %% 7iii) Battery capacity and current
    fprintf("\n<strong>Battery Capacity and Current</strong>\n");
    % Mission energy with the design factor, against the energy usable above
    % the reserve. Section 9's missions per charge is the ratio of the two
    ERequired = DF * ETotal; % Wh, with design factor
    capacityRequired = ERequired / VBattery * 1000; % mAh
    capacityUsable = EUsable / VBattery * 1000; % mAh
    fprintf("  Required with design factor %.2f = %.3f Wh (%.0f mAh), usable above the %.0f %% reserve = %.2f Wh (%.0f mAh of %.0f mAh)\n", DF, ERequired, capacityRequired, finalChargePct, EUsable, capacityUsable, battery.capacity);
    if ERequired > EUsable
        warning("Required %.0f mAh is more than the %.0f mAh usable above the %.0f %% reserve (%s)", capacityRequired, capacityUsable, finalChargePct, thisWeightCaseName);
    end
    % Worst-case instantaneous draw: biggest mode peak plus the control system
    PPeakTotal = max(modes.PPeak(~flagBadMode)) + PControls; % W
    IPeakTotal = PPeakTotal / VBattery; % A
    fprintf("  Peak battery draw %.1f W (%.2f A) against %.2f A continuous capability\n", PPeakTotal, IPeakTotal, battery.IMaxContinuous);
    if IPeakTotal > battery.IMaxContinuous
        warning("Peak current %.2f A is over the battery's %.2f A continuous rating (%s)", IPeakTotal, battery.IMaxContinuous, thisWeightCaseName);
    end

    caseResults(ir).power = struct("tCalc", tCalc, "EPropCalc", EPropCalc, ...
        "ETotal", ETotal, "ERequired", ERequired, "PAvgTotal", PAvgTotal, "PControls", PControls);
    if flagCalcTrace
        tracePower;
    end
end

%% 8) Bonus Characteristics
fprintf("\n<strong>---------- Bonus Characteristics ----------</strong>\n\n");
% Not part of the mission, just interesting to know
for ir = 1:numel(caseResults)
    if caseResults(ir).isDropCase
        continue; % bonus characteristics are per weight, not per mission
    end
    W_lbf = caseResults(ir).W / N_per_lbf; % lbf
    aero = caseResults(ir).aero;
    % Labeled by weight only, since these don't depend on the mission
    if caseResults(ir).weightCase == "Payload throughout"
        thisWeightCaseName = aero.label + " | With payload";
    else
        thisWeightCaseName = aero.label + " | Without payload";
    end
    vStall = caseResults(ir).vStall * ft_per_m; % ft/s
    fprintf("\n========== %s ==========\n", thisWeightCaseName);

    %% 8i) Straight Gliding
    fprintf("\n<strong>Glide Analysis</strong>\n");
    % Power off, steady straight glide (source [2]): tan(gamma) = D / L,
    % glide ratio = L/D, sink rate = V sin(gamma)
    CLGlide = linspace(AeroModel.bestLDCLMin, aero.CLmax, 4001)';
    CDGlide = aero.CDofCL(CLGlide);
    gammaGlide = atan(CDGlide ./ CLGlide); % rad
    vGlide = sqrt(2 .* W_lbf .* cos(gammaGlide) ./ (rho .* S .* CLGlide)); % ft/s
    sinkGlide = vGlide .* sin(gammaGlide); % ft/s
    [~, iBestGlide] = max(CLGlide ./ CDGlide);
    [~, iMinSink] = min(sinkGlide);
    fprintf("  Best glide (max L/D):\n");
    fprintf("    Glide ratio     = %.2f (%.1f ft of distance per ft of altitude)\n", CLGlide(iBestGlide) / CDGlide(iBestGlide), CLGlide(iBestGlide) / CDGlide(iBestGlide));
    fprintf("    Glide angle     = %.2f deg\n", gammaGlide(iBestGlide) * 180 / pi);
    fprintf("    Speed           = %.2f ft/s (%.2f x Vstall), CL = %.3f\n", vGlide(iBestGlide), vGlide(iBestGlide) / vStall, CLGlide(iBestGlide));
    fprintf("    Sink rate       = %.2f ft/s (%.0f ft/min)\n", sinkGlide(iBestGlide), sinkGlide(iBestGlide) * 60);
    fprintf("    Glide distance from operatingAltitude (%.0f ft) = %.0f ft\n", operatingAltitude, operatingAltitude * CLGlide(iBestGlide) / CDGlide(iBestGlide));
    fprintf("  Min sink:\n");
    fprintf("    Sink rate       = %.2f ft/s (%.0f ft/min)\n", sinkGlide(iMinSink), sinkGlide(iMinSink) * 60);
    fprintf("    Speed           = %.2f ft/s (%.2f x Vstall), CL = %.3f\n", vGlide(iMinSink), vGlide(iMinSink) / vStall, CLGlide(iMinSink));
    fprintf("    Glide ratio     = %.2f\n", CLGlide(iMinSink) / CDGlide(iMinSink));
    if iBestGlide == numel(CLGlide) || iMinSink == numel(CLGlide)
        warning("Best glide or min sink is at CLmax (%s), the real optimum is beyond what the wing can fly at", thisWeightCaseName);
    end

    %% 8ii) Max Thrust Propulsion Mode
    fprintf("\n<strong>Max Thrust Mode</strong>\n");
    % Thrust at the highest the propulsion system can run (up to full throttle
    % or the motor/prop RPMmax), standing still and at stall speed
    PStateStatic = PerformanceUtils.maxThrustState(motorPropAssy, bc, 0, esc, ...
        numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    fprintf("  Static (0 ft/s):\n");
    fprintf("    Thrust          = %.3f lbf (T/W = %.3f)\n", PStateStatic.TUsed / N_per_lbf, PStateStatic.TUsed / N_per_lbf / W_lbf);
    PerformanceUtils.printPowerState(PStateStatic, motorPropAssy.motor, esc, battery);
    PStateMaxStall = PerformanceUtils.maxThrustState(motorPropAssy, bc, vStall / ft_per_m, esc, ...
        numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    fprintf("  At stall speed (%.2f ft/s):\n", vStall);
    fprintf("    Thrust          = %.3f lbf (T/W = %.3f)\n", PStateMaxStall.TUsed / N_per_lbf, PStateMaxStall.TUsed / N_per_lbf / W_lbf);
    PerformanceUtils.printPowerState(PStateMaxStall, motorPropAssy.motor, esc, battery);
    if flagCalcTrace
        traceBonus;
    end
end

%% 9) Endurance Estimate
fprintf("\n<strong>---------- Endurance Estimate ----------</strong>\n\n");
% Same basis as the capacity check in section 7: the mission energy times
% the design factor, against the energy usable above the reserve
fprintf("Usable battery energy is %.2f Wh (%.0f %% of %.2f Wh kept in reserve)\n", EUsable, finalChargePct, battery.energy);
% Time in s as "X min Y s", rounded to the nearest second
minSec = @(t) sprintf("%d min %d s", floor(round(t) / 60), mod(round(t), 60));
for ir = 1:numel(caseResults)
    pw = caseResults(ir).power;
    modes = caseResults(ir).modes;
    fprintf("\n========== %s ==========\n", caseResults(ir).name);
    % Flying the mission profile over and over
    fprintf("  Mission profile (%s, %.1f W average): %s, or %.2f missions per charge\n", minSec(pw.tCalc), pw.PAvgTotal, minSec(EUsable / (DF * pw.PAvgTotal) * 3600), EUsable / pw.ERequired);
    % Cruising the whole time
    PCruiseTotal = modes.PAvg(modes.name == "Cruise") + pw.PControls; % W
    fprintf("  Cruise the whole time (%.1f W): %s\n", PCruiseTotal, minSec(EUsable / (DF * PCruiseTotal) * 3600));
    if flagCalcTrace
        traceEndurance;
    end
end
if flagCalcTrace
    tracer.close();
end

%% Results returned to EnduranceSim
results.caseResults = caseResults; % one entry per aero model x weight case, with modes and power
results.EUsable = EUsable; % Wh
results.W = W; % lbf, takeoff weight with payload
results.W0 = W0; % lbf, without payload
results.WPowerPlant = WPowerPlant; % oz, prop and power system components
results.PControls = PControls; % W from the battery, receiver and servos
results.components = struct("airfoil", airfoil, "motorPropAssy", motorPropAssy, "esc", esc, ...
    "receiver", receiver, "battery", battery, "servos", {servos}, "wingBody", {wingBody}, ...
    "aeroModels", {aeroModels});

end
