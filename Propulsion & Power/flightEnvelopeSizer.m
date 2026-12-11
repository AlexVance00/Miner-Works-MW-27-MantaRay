% This script is meant to be used to size propulsion and power system
% components based on estimated and known properties of an electric-powered
% RC-controlled hobby scale aircraft. The workflow is as follows:
% 0) Optional XFLR5 simulation parameter estimation (for obtaining
%       estimations for airfoil coefficient curves)
% 1) Initialize data for properties manually set by user
% 2) Read in data from configs chosen by user
% 3) Parse and clean all data (unit conversions, etc.)
% 4) Analyze data and calculate thrust available, power available, thrust
%       required (drag), and power required. Do this for operation modes
%       both WITH and WITHOUT payload(s)
% 5) Make surfplots for excess T and P for payload and no-payload cases,
%       sweeping across v and RPM (Optional, set by flag)
% 6) Calculate speed, thrust required, and power consumption for these operation modes both WITH and WITHOUT payload(s):
%   i) Takeoff
%   ii) Climb
%   iii) Cruise
%   iv) Max speed
%   v) Banking
%   vi) Descent
%   vii) Landing
% 7) Power consumption by system over mission duration
% 8) Bonus characteristics:
%   i) Glide ratio and sink rate
%   ii) Max thrust (static and at stall speed)
% 9) Endurance Estimate
% -------------------------------------------------------------------------
% Dependencies
%   1) Airfoil.m Version 2.0
%   2) MotorPropAssy.m Version 1.0
%   3) 
% -------------------------------------------------------------------------
% Assumptions
%   1) 
%   2) Various geometry values of the plane are estimated: c (only for Re
%       and M estimations), b, S, W, e (Oswald efficiency factor), and
%       eta_prop (propeller efficiency)
%   3) Air density constant at operating altitude (all operating altitudes
%       are low and close to each other, <= ~600 ft)
%   4) Currently, only set up to analyze one configuration at a time. That
%       is 1 airfoil, 1 motor, 1 propeller, 1 ESC
%   5) 2 motors, 1 ESC per motor, 1 propeller per motor, same airfoil for
%       entire vehicle
%   6) 
% -------------------------------------------------------------------------
% Comments
%   1) Sources will be referenced as "source [#]" or similar
%   2) Assumptions will be referenced as "assumption [#]" or similar
% -------------------------------------------------------------------------
% Sources
%   1) http://www.braeunig.us/space/atmos.htm
%   2) Raymer, Aircraft Design: A Conceptual Approach
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github) and Adrien Hartman
% (adrienh01 on Github) partially with Claude Sonnet 5.5 
% -------------------------------------------------------------------------

clc
clear
close all

% Classes are in src/ and the calculation trace code in trace/
addpath(fullfile(fileparts(mfilename("fullpath")), "src"), fullfile(fileparts(mfilename("fullpath")), "trace"));

%% 0) XFLR5 Parameter Estimations
% Settable flag for executing this section
flagEstimateXFLR5Params = false;
if flagEstimateXFLR5Params
    fprintf("<strong>---------- XFLR5 Parameter Estimations ----------</strong>\n\n");
    % This section aims to estimate Reynold's and Mach numbers for use in XFLR5
    % analysis, can be used externally to obtain airfoil coefficient data
    % Estimate chord (it's the characteristic length for Re  in this context)
    ic = 12.73; % ft
    % Convert chord from in to ft
    ic = ic / 12;
    % Need a nominal speed -> estimate
    u = 50; % ft/s
    % Need air kinematic viscosity, nu -> estimate (used standard atmosphere 
    % conditions at sea level, source [1])
    % Was able to find mu, dynamic viscosity. Use density to convert to
    % kinematic
    mu = 1.81206E-5; % Pa-s
    rho = 1.22500; % kg/m^3
    nu = mu / rho; % m^2/s
    % Convert from m^2/s to ft^2/s
    nu = nu  * 10.7639;
    % Finally, estimate Reynold's Number
    Re = ic * u / nu;
    % Estimate Mach Number now
    % Get temperature using source [1], estimating as that of standard
    % atmosphere at sea level
    T = 288; % K
    % Convert from K to deg R
    T = T * 1.8;
    % Use common estimate for specific heat ratio of air
    gammay = 1.4;
    % Use common value for air's gas constant
    R_air = 1716; % (lbf-ft)/(slug-deg R)
    % Get speed of sound
    a = sqrt(gammay * R_air * T); % ft/s
    % Finally calculate Mach Number
    M = u / a;
    % Print estimated values
    fprintf("Estimated Reynold's Number: %.2f\n", Re);
    fprintf("Estimated Mach Number: %.5f\n", M);
    % Clear variables so they don't mess with later work
    clear ic u mu rho nu Re T gammay R_air a M flagEstimateXFLR5Params
end

%% 1) Manual data input
fprintf("\n<strong>---------- Manual Inputs ----------</strong>\n\n");
% Geometry properties of aircraft
b = 90;              % span, in
S = 6.69;            % planform area, ft^2
WAirframe = 105;     % weight with payload but without any prop or power system
                     % component, oz. Their weights are added in section 2
Wp = 9.5;            % payload weight, oz
e = 0.67;            % Oswald efficiency factor
CD0 = 0.06;          % Parasite drag coefficient
% Convert units for
    % b from in to ft
b = b / 12;
    % Wp from oz to lbf
Wp = Wp / 16;
% Calculate aspect ratio, AR
AR = b^2 / S;
% Store geometry properties in struct for easy parsing into methods
geom.b = b;
geom.S = S;
geom.Wp = Wp;
geom.e = e;
geom.AR = AR;
geom.CD0 = CD0;
% Convert some geom props to SI for later
ft_per_m = PerformanceUtils.ft_per_m;   % ft/m
N_per_lbf = PerformanceUtils.N_per_lbf; % N/lbf
geom_SI = geom;
geom_SI.b = geom.b ./ ft_per_m;
geom_SI.S = geom.S ./ ft_per_m.^2;
geom_SI.Wp = geom.Wp .* N_per_lbf;

% Motor assumptions & settings
eta_prop = 0.8; % efficiency factor
numMotors = 2;
installedThrustLosses = 20; % As percent (%)
% Settable flag for applying thrust losses in calculations
flagApplyThrustLosses = true; % Applies all or no thrust losses

% true: calibrate the whole chain from the ESC input to the prop (ESC, motor
% and wiring together) to the motor's bench test with this prop. false:
% config values of R and I_o with the estimated ESC efficiency. Run both ways
% to compare
flagCalibratePowertrain = true;

% Flag for making surfplots for excess T and P for payload and no-payload
% weight cases
flagMakeExcessSurfPlots = false;

% Aero source cases. Each entry is one aero model, and section 4 runs every
% aero model against every weight case. Comment lines in/out to choose what
% to run.
%   liftSource: "airfoil" (finite-wing lift curve from the airfoil, CLmax
%       from the airfoil's max 2D cl) or "wingBodySim" (simulated wing-body table)
%   dragSource: "estimate" (CD0 + CL^2/(pi e AR) from the inputs above),
%       "wingBodySimCD0" (simulated CD0(CL) + induced drag from e), or
%       "wingBodySim" (simulated total CD)
aeroCases = struct("liftSource", {}, "dragSource", {});
aeroCases(end+1) = struct("liftSource", "airfoil",     "dragSource", "estimate");
% aeroCases(end+1) = struct("liftSource", "airfoil",     "dragSource", "wingBodySimCD0");
% aeroCases(end+1) = struct("liftSource", "airfoil",     "dragSource", "wingBodySim");
% aeroCases(end+1) = struct("liftSource", "wingBodySim", "dragSource", "estimate");
% aeroCases(end+1) = struct("liftSource", "wingBodySim", "dragSource", "wingBodySimCD0");
aeroCases(end+1) = struct("liftSource", "wingBodySim", "dragSource", "wingBodySim");
% Turn whole groups of aero cases on/off. Airfoil-based = neither lift nor
% drag uses the wing-body sim. Anything using the sim (including mixed cases
% like airfoil lift + sim drag) counts as wing-body sim-based
flagRunAirfoilCases = false;
flagRunWingBodySimCases = true;
% Apply the flags to the list above
isSimCase = [aeroCases.liftSource] == "wingBodySim" | startsWith([aeroCases.dragSource], "wingBodySim");
aeroCases = aeroCases((flagRunAirfoilCases & ~isSimCase) | (flagRunWingBodySimCases & isSimCase));
if isempty(aeroCases)
    error("No aero cases enabled: check the flags and the commented-out aeroCases entries");
end
% Factor applied to the airfoil's max 2D cl to get CLmax (1 = no knockdown).
% Doesn't affect the simulated CLmax
CLmaxKnockdown = 1;
% Minimum cruise speed as a multiple of stall speed. If max L/D cruise is
% slower than this, cruise is bumped up to this multiple of vStall
minCruiseToStallRatio = 1.5;
% Altitude above the ground that the climb ends at, ft. Climb time is the
% time to gain whatever height the takeoff transition doesn't already give
operatingAltitude = 200; % ft
% Durations of the modes whose time isn't calculated, s
durationCruise = 567; % s
durationMaxSpeed = 120; % s
durationTurning = 60; % s, total time spent turning, placeholder
turnBankAngleDeg = 45; % deg, bank angle of the level turn used for the turning power
% Level turns (Raymer [2])
nMaxStructural = 3; % structural load factor limit, placeholder
flagPlotTurnRate = false; % plot turn rate vs speed (stall to max speed) for each case, marks corner speed

% Descent (6vi) and landing (6vii), after Raymer [2] sec. 17.9. Anything
% here that isn't set in stone is up to the designer
descentAngleDeg = 5; % deg, steady descent flight path angle asked for. If the
                     % airframe can't hold it unpowered (needs less drag than it
                     % has), it glides at its own idle angle instead
descentSpeedRatio = 1.4; % descent speed / Vstall
hObstacleLanding = 20; % ft, obstacle height cleared on approach (Raymer: 50 ft for FAR 23), placeholder
approachAngleDeg = 3; % deg, approach flight path angle (Raymer: usually 3 deg)
approachSpeedRatio = 1.3; % approach speed / Vstall
flareSpeedRatio = 1.23; % flare speed / Vstall (Raymer)
touchdownSpeedRatio = 1.15; % touchdown speed / Vstall (Raymer)
tFreeRoll = 1; % s, free roll after touchdown before braking, no deceleration (Raymer)
muLandingRoll = 0.04; % ground friction coefficient on rollout. Raymer: 0.3 to 0.5 with wheel brakes
CLLandingRoll = 0.3; % CL on the ground during rollout (aircraft on its wheels), placeholder
% Reverse thrust (ESC supports it)
flagReverseThrust = false; % include reverse thrust during the braking roll
reverseThrustFraction = 0.4; % reverse thrust as a fraction of max forward thrust at the same speed,
                             % placeholder (reversed props are inefficient). Assumes the motor
                             % runs at full throttle in reverse, so battery power is that of max forward thrust
% Drag paddles on landing, modeled as flat plates normal to the flow
flagDragPaddles = false; % deploy drag paddles during the landing rollout
flagDragPaddlesOnApproach = false; % also deploy them during approach and flare (needs flagDragPaddles)
SDragPaddles = 0.25; % ft^2, total frontal area of all paddles, placeholder
CDPaddleFlat = 1.2; % drag coefficient of a flat plate normal to the flow, based on its own area
dCLDragPaddles = 0; % change in CL from paddles (negative for downforce), placeholder. 0 gives no credit for downforce
dCDDragPaddles = CDPaddleFlat * SDragPaddles / S; % change in CD, based on the planform area

% Power plant (section 7)
DF = 1.2; % design factor on required battery energy capacity
finalChargePct = 30; % pct of full charge to not take the battery below, so as not to damage it
VServos = 6; % V, servo supply voltage
etaBEC = 0.85; % efficiency of the BEC feeding the receiver and servos (from Adrien's assumptions)
% Servos, one entry per servo config (servo configs are named in section 2)
% 6 control surface, 6 bay door and LG fold-downs, 1 payload release, 1 front LG steering, 3 LG extenders
servoCounts = [6, 6, 1, 1, 3]; % how many of each servo
servoDutyCycles = [0.05, 0.02, 0.01, 0.01, 0.01]; % fraction of time each type is under load

% Calculation trace
flagCalcTrace = true; % true: write every calculation (equation, values subbed in,
                       % result) to calcTraceFile, for checking the math by hand
calcTraceFile = "calcTrace.txt";

% Atmospheric properties
rho = 0.0023769; % Sea level air density from source [1], slug/ft^3

% Print out what parameters were set to
fprintf("\tb = %.2f ft\n" + ...
        "\tS = %.2f ft^2\n" + ...
        "\tAR auto-calculated as %.2f\n" + ...
        "\tWp = %.2f lbf\n" + ...
        "\tWAirframe = %.1f oz\n" + ...
        "\te = %.2f\n" + ...
        "\tCD0 = %.3f\n" + ...
        "\teta_prop = %d %%\n" + ...
        "\tnumMotors = %d\n" + ...
        "\tinstalledThrustLosses = %d %%\n" + ...
        "\tflagApplyThrustLosses = %d\n" + ...
        "\tflagMakeExcessSurfPlots = %d\n" + ...
        "\trho (of air) = %f slug/ft^3\n", b, S, AR, Wp, WAirframe, e, CD0, eta_prop * 100, numMotors, installedThrustLosses, flagApplyThrustLosses, flagMakeExcessSurfPlots, rho);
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
        "\ttFreeRoll = %.1f s, muLandingRoll = %.3f, CLLandingRoll = %.2f\n" + ...
        "\tflagReverseThrust = %d (reverseThrustFraction = %.2f)\n" + ...
        "\tflagDragPaddles = %d (on approach: %d), dCDDragPaddles = %.4f, dCLDragPaddles = %.3f\n" + ...
        "\tDF = %.2f\n" + ...
        "\tfinalChargePct = %.0f %%\n" + ...
        "\tVServos = %.1f V\n" + ...
        "\tetaBEC = %.2f\n", operatingAltitude, minCruiseToStallRatio, durationCruise, durationMaxSpeed, durationTurning, turnBankAngleDeg, nMaxStructural, flagPlotTurnRate, descentAngleDeg, descentSpeedRatio, hObstacleLanding, approachAngleDeg, approachSpeedRatio, flareSpeedRatio, touchdownSpeedRatio, tFreeRoll, muLandingRoll, CLLandingRoll, flagReverseThrust, reverseThrustFraction, flagDragPaddles, flagDragPaddlesOnApproach, dCDDragPaddles, dCLDragPaddles, DF, finalChargePct, VServos, etaBEC);

%% 2) Read in data from configs
fprintf("\n<strong>---------- Config Data Read-In ----------</strong>\n\n");
% Change config names to read in different data. Check the respective
% *_data.txt files to learn more
airfoilConfigName = "e193r3";
motorConfigName = "Cobra_C3510_16";
% propellerConfigName = "APC_8x6E";
propellerConfigName = "APC_10x5E";
ESCConfigName = "Aerostar_RVS_G2_30A";
wingBodySimConfigName = "VSPAERO_v6"; % only read if an aeroCases entry uses it
receiverConfigName = "FrSky_Archer_R10Plus";
batteryConfigName = "LiperiorEndurance_6000mAh_3S_80C";
% Servo configs from servo.txt, same order as servoCounts and servoDutyCycles
% in section 1. PLACEHOLDER names, replace them with real configs
servoConfigNames = ["MG996R", "HS55", "HS55", "HS55", "HS55"];
% Print statements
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
% Call class constructors with config names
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
% Only read the wing-body sim data if some aero case uses it
usesWingBodySim = any([aeroCases.liftSource] == "wingBodySim") || any(startsWith([aeroCases.dragSource], "wingBodySim"));
if usesWingBodySim
    fprintf("Read wing-body sim config data for:\n\t");
    disp(wingBodySimConfigName);
    wingBodySim = WingBodySim(wingBodySimConfigName);
else
    wingBodySim = [];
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
fprintf("Prop and power system weighs %.2f oz\n", WPowerPlant);
fprintf("Takeoff weight is %.2f lbf with payload, %.2f lbf without\n", W, W0);

% Section 3 is unchanged (a0, alpha_L0 and the cl/cd arrays are still used by cruise method 2).

%% 3) Parse/clean data
fprintf("\n<strong>Parsing Data...</strong>\n\n");
% Airfoil data
a0 = airfoil.a0;                       % 2D lift curve slope, 1/deg
alpha_L0 = airfoil.alpha_L0;           % Zero-lift AoA, deg
rawAlphaData = airfoil.c_d.alpha(:);   % AoA data, deg
rawcdData = airfoil.c_d.c_d(:);        % 2D/profile drag coefficient
rawclData = airfoil.c_l.c_l(:);        % 2D/profile lift coefficient
% Convert 2D lift curve slope, a0 from 1/deg to 1/rad
a0 = a0 .* 180 ./ pi;
% Convert zero lift angle of attack and angle of attack datapoints from deg
% to rad
alpha_L0 = alpha_L0 ./ 180 .* pi;
rawAlphaData = rawAlphaData ./ 180 .* pi;
% Ignore angles of attack below which cl is negative (lower than alpha_L0)
    % Make mask
alphaDataPosclMask = rawAlphaData >= alpha_L0;
    % Apply mask to arrays for angle of attack and 2D drag coefficient
alphaDataPoscl = rawAlphaData(alphaDataPosclMask);
cdDataPoscl = rawcdData(alphaDataPosclMask);
clDataPoscl = rawclData(alphaDataPosclMask);

% Motor data
    % Convert from percent (%) to fraction/factor
installedThrustLosses = installedThrustLosses / 100;
fprintf("\n<strong>Checking whether to apply thrust losses...</strong>\n\n");
% Apply thrust losses if flag is enabled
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
        wingBodySim = wingBodySim, ...
        CLmaxKnockdown = CLmaxKnockdown);
end

% Printouts
fprintf("\n<strong>Data Parsed</strong>\n\n");
disp(airfoil);
disp(motorPropAssy);
disp(esc);
disp(receiver);
disp(battery);
disp(servos);
if usesWingBodySim
    disp(wingBodySim);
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
bcs = string(fieldnames(motorPropAssy.perfData)); % bcs - batteryConfigs
for bc = bcs
    fprintf("Max RPM of propeller %s with motor %s for battery config %s is %d RPM\n", motorPropAssy.propeller.name, motorPropAssy.motor.name, erase(bc, "Battery"), motorPropAssy.perfData.(bc).RPMmax);
end
vCount = 20; % number of speeds to sweep through
flagJustCheckFirstBC = true; % True: just reads data for first battery config
if ~flagJustCheckFirstBC
    error("Analysis of motorPropAssy objects with multiple valid battery configurations (e.g 3S, 4S, etc.) not yet implemented\n");
end
bc = bcs(1);

% Cases to run by weight, weights in lbf. Add more here to run more weightCases
weightCases = struct("name", {"Payload", "No payload"}, "W", {W, W0});
% One flat list of results, one entry per aero model x weight case
caseResults = struct("name", {}, "aero", {}, "W", {}, "vStall", {}, "available", {}, "req", {}, "excess", {});
ir = 0;
for ia = 1:numel(aeroModels)
    aero = aeroModels{ia};
    for iw = 1:numel(weightCases)
        ir = ir + 1;
        % Because each case's weight is input in lbf, must be converted to N
        % when pulled out to be used with other SI quantities
        W_SI = weightCases(iw).W * N_per_lbf; % lbf to N
        caseResults(ir).name = aero.label + " | " + weightCases(iw).name;
        fprintf("\n========== %s ==========\n", caseResults(ir).name);
        fprintf("Max CL is %.4f\n", aero.CLmax);
        caseResults(ir).aero = aero;
        caseResults(ir).W = W_SI;
        % Stall speed, speed at CLMax where L = W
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
% Settable flag to plot next portion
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
    % The sections below for different modes still use the
    % earlier variable names, for the payload case, in ft/s, N, and W. Unpack
    % each case into those names, keeping only the RPM columns that were valid
    % propResults will be different depending on the aero model and weight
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
    %% 6) Case header, printed once for all the mode analyses below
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
    % Assumption from Raymer [2]
    vTakeoff = vStall * 1.1; % ft/s
    % fric. coeff. during ground roll (firm dirt, Raymer [2])
    muGroundroll = 0.04; % ground-roll friction coefficient
    % SR is 3*vTakeoff (rotation distance for ~1 s rotation, Raymer [2])
    SR = 3 * abs(vTakeoff); % ft  (rotation-segment distance)
    tRotation = 1; % s

    CLTakeoff = CLMax;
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
    % (6ii), no obstacle clearance segment. Raymer [2]: Vtransition =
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
    % Cruise is level, zero acceleration flight, so thrust must equal drag
    % Find alpha for max L/D from the aero model - maximizes range, min thrust required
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
        % Invoking assumption that there is only one motorPropAssy object and
        % only one bc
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

    %% 6iv) Max Speed Speed & Thrust Analysis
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
    % Level turn at constant speed and altitude, Raymer [2]: load factor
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
    % needed to stay 1.2x above the stall speed in the turn. Thrust equals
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
    end

    %% 6vii) Landing Speed & Thrust Analysis
    fprintf("\n<strong>Landing Analysis</strong>\n");
    % Raymer [2] sec. 17.9: approach from the obstacle at angle gammaA,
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
PServoEach = servos.averagePower(VServos); % W, average per servo, 1 x number of servo types
for k = 1:numel(servos)
    fprintf("Servo %s: %d of them at duty cycle %.2f, %.3f W each at %.1f V\n", servos(k).name, servoCounts(k), servos(k).dutyCycle, PServoEach(k), VServos);
end
PServosTotal = sum(servoCounts(:) .* PServoEach(:)); % W
% Receiver and servos run off the ESC's BEC, so the battery supplies more
% than they use
PControls = (PReceiver + PServosTotal) / etaBEC; % W from the battery
fprintf("Control system draws %.3f W (%.3f W receiver + %.3f W servos, over BEC efficiency %.2f) from the battery\n", PControls, PReceiver, PServosTotal, etaBEC);
% Power plant capability
fprintf("Battery can supply %.2f A (%.0f W) continuously\n", battery.IMaxContinuous, battery.PMaxContinuous);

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
    ERequired = DF * ETotal; % Wh, with design factor
    capacityRequired = ERequired / VBattery * 1000; % mAh
    fprintf("  Required capacity with design factor %.2f = %.3f Wh (%.0f mAh), battery has %.2f Wh (%.0f mAh)\n", DF, ERequired, capacityRequired, battery.energy, battery.capacity);
    if capacityRequired > battery.capacity
        warning("Required capacity %.0f mAh is more than the battery's %.0f mAh (%s)", capacityRequired, battery.capacity, thisWeightCaseName);
    end
    % Worst-case instantaneous draw: biggest mode peak plus the control system
    PPeakTotal = max(modes.PPeak(~flagBadMode)) + PControls; % W
    IPeakTotal = PPeakTotal / VBattery; % A
    fprintf("  Peak battery draw %.1f W (%.2f A) against %.2f A continuous capability\n", PPeakTotal, IPeakTotal, battery.IMaxContinuous);
    if IPeakTotal > battery.IMaxContinuous
        warning("Peak current %.2f A is over the battery's %.2f A continuous rating (%s)", IPeakTotal, battery.IMaxContinuous, thisWeightCaseName);
    end
    fprintf("  Power plant rating %.2f W/lbf (battery max continuous power over weight)\n", battery.PMaxContinuous / W_lbf);

    caseResults(ir).power = struct("tCalc", tCalc, "EPropCalc", EPropCalc, ...
        "ETotal", ETotal, "PAvgTotal", PAvgTotal, "PControls", PControls);
    if flagCalcTrace
        tracePower;
    end
end

%% 8) Bonus Characteristics
fprintf("\n<strong>---------- Bonus Characteristics ----------</strong>\n\n");
% Not part of the mission, just interesting to know
for ir = 1:numel(caseResults)
    thisWeightCaseName = caseResults(ir).name;
    W_lbf = caseResults(ir).W / N_per_lbf; % lbf
    aero = caseResults(ir).aero;
    vStall = caseResults(ir).vStall * ft_per_m; % ft/s
    fprintf("\n========== %s ==========\n", thisWeightCaseName);

    %% 8i) Straight Gliding
    fprintf("\n<strong>Glide Analysis</strong>\n");
    % Power off, steady straight glide (Raymer [2]): tan(gamma) = D / L,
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
% Nominal estimate, no design factor. The battery isn't taken below
% finalChargePct so as not to damage it
EUsable = battery.energy * (1 - finalChargePct / 100); % Wh
fprintf("Usable battery energy is %.2f Wh (%.0f %% of %.2f Wh kept in reserve)\n", EUsable, finalChargePct, battery.energy);
for ir = 1:numel(caseResults)
    pw = caseResults(ir).power;
    modes = caseResults(ir).modes;
    fprintf("\n========== %s ==========\n", caseResults(ir).name);
    % Flying the mission profile over and over
    fprintf("  Mission profile (%.0f s, %.1f W average): %.1f min, or %.2f missions per charge\n", pw.tCalc, pw.PAvgTotal, EUsable / pw.PAvgTotal * 60, EUsable / pw.ETotal);
    % Cruising the whole time
    PCruiseTotal = modes.PAvg(modes.name == "Cruise") + pw.PControls; % W
    fprintf("  Cruise the whole time (%.1f W): %.1f min\n", PCruiseTotal, EUsable / PCruiseTotal * 60);
    if flagCalcTrace
        traceEndurance;
    end
end
if flagCalcTrace
    tracer.close();
end
