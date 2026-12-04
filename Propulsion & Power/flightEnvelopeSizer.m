% This script is meant to be used to size propulsion and power system
% components based on estimated and known properties of an electric-powered
% RC-controlled hobby scale aircraft. The workflow is as follows:
% 0) Optional XFLR5 simulation parameter estimation (for obtaining
%       estimations for airfoil coefficient curves)
% 1) Initialize data for properties manually set by user
% 2) Read in data from configs chosen by user
% 3) Parse and clean all data (unit conversions, etc.)
% 4) Analyze data and calculate thrust available, power available, thrust
%       required (drag), and power required. Do this for weightCases:
%   i) With payload(s)
%   ii) Without payload(s)
% 5) Make surfplots for excess T and P for payload and no-payload cases,
%       sweeping across v and RPM (Optional, set by flag)
% 6) Calculate speed, thrust required, and power consumption for these operation modes both WITH and WITHOUT payload(s):
%   i) Takeoff
%   ii) Climb
%   iii) Cruise
%   iv) Max speed
%   v) Banking
%   vii) Descent
%   viii) Landing
% 7) Power consumption by system over mission duration
% 8) Bonus characteristics:
%   i) Glide ratio and sink rate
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

%% 0) XFLR5 Parameter Estimations
% Settable flag for executing this section
flagEstimateXFLR5Params = true;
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
W = 105;             % Total takeoff weight, oz
Wp = 9.5;            % payload weight, oz
W0 = W - Wp;         % Total weight without payload weight, oz
e = 0.67;            % Oswald efficiency factor
CD0 = 0.06;          % Parasite drag coefficient
% Convert units for
    % b from in to ft
b = b / 12;
    % W, Wp, and W0 from oz to lbf
W = W / 16;
Wp = Wp / 16;
W0 = W0 / 16;
% Calculate aspect ratio, AR
AR = b^2 / S;
% Store geometry properties in struct for easy parsing into methods
geom.b = b;
geom.S = S;
geom.Wp = Wp;
geom.W = W;
geom.W0 = W0;
geom.e = e;
geom.AR = AR;
geom.CD0 = CD0;
% Convert some geom props to SI for later
ft_per_m = PerformanceUtils.ft_per_m;   % ft/m
N_per_lbf = PerformanceUtils.N_per_lbf; % N/lbf
geom_SI = geom;
geom_SI.b = geom.b ./ ft_per_m;
geom_SI.S = geom.S ./ ft_per_m.^2;
geom_SI.W = geom.W .* N_per_lbf;
geom_SI.W0 = geom.W0 .* N_per_lbf;
geom_SI.Wp = geom.Wp .* N_per_lbf;

% Motor assumptions & settings
eta_prop = 0.8; % efficiency factor
numMotors = 2;
installedThrustLosses = 20; % As percent (%)
% Settable flag for applying thrust losses in calculations
flagApplyThrustLosses = true; % Applies all or no thrust losses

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
operatingAltitude = 100; % ft
% Durations of the modes whose time isn't calculated, s
durationCruise = 600; % s
durationMaxSpeed = 30; % s

% Atmospheric properties
rho = 0.0023769; % Sea level air density from source [1], slug/ft^3

% Print out what parameters were set to
fprintf("\tb = %.2f ft\n" + ...
        "\tS = %.2f ft^2\n" + ...
        "\tAR auto-calculated as %.2f\n" + ...
        "\tWp = %.2f lbf\n" + ...
        "\tW = %.2f lbf\n" + ...
        "\tW0 auto-calculated as %.2f lbf\n" + ...
        "\te = %.2f\n" + ...
        "\tCD0 = %.3f\n" + ...
        "\teta_prop = %d %%\n" + ...
        "\tnumMotors = %d\n" + ...
        "\tinstalledThrustLosses = %d %%\n" + ...
        "\tflagApplyThrustLosses = %d\n" + ...
        "\tflagMakeExcessSurfPlots = %d\n" + ...
        "\trho (of air) = %f slug/ft^3\n", b, S, AR, Wp, W, W0, e, CD0, eta_prop * 100, numMotors, installedThrustLosses, flagApplyThrustLosses, flagMakeExcessSurfPlots, rho);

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
% Print statements
fprintf("Read airfoil config data for:\n\t");
disp(airfoilConfigName);
fprintf("Read motor config data for:\n\t");
disp(motorConfigName);
fprintf("Read propeller config data for:\n\t");
disp(propellerConfigName);
fprintf("Read ESC config data for:\n\t");
disp(ESCConfigName);
% Call class constructors with config names
airfoil = Airfoil(airfoilConfigName);
motorPropAssy = MotorPropAssy(motorConfigName, propellerConfigName);
esc = ESC(ESCConfigName);
% Only read the wing-body sim data if some aero case uses it
usesWingBodySim = any([aeroCases.liftSource] == "wingBodySim") || any(startsWith([aeroCases.dragSource], "wingBodySim"));
if usesWingBodySim
    fprintf("Read wing-body sim config data for:\n\t");
    disp(wingBodySimConfigName);
    wingBodySim = WingBodySim(wingBodySimConfigName);
else
    wingBodySim = [];
end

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

% Printouts
fprintf("\n<strong>Data Parsed</strong>\n\n");
disp(airfoil);
disp(motorPropAssy);
disp(esc);

%% 4i) and 4ii) Thrust/Power Capability and Requirements WITH and WITHOUT Payload
fprintf("\n<strong>---------- Available & Required Thrust & Power Calcs. ----------</strong>\n\n");
% Weight enters through stall speed (the lower bound of the speed sweep) and
% the required side (CL, trim angle of attack, CD, drag). The aero model sets
% CLmax (so stall speed) and the alpha and CD for each CL. Thrust and power
% available (T, P, Pe vs v and RPM) don't depend on payload. Each case below
% runs the same PerformanceUtils steps for one aero model and one weight.
% PerformanceUtils works in SI, so convert here. These are the same
% conversion factors used elsewhere in this script
S_SI = S / ft_per_m^2;                % ft^2 to m^2
rho_SI = rho * N_per_lbf * ft_per_m^4;  % slug/ft^3 to kg/m^3
% One AeroModel per entry in aeroCases (section 1). Only e, AR, and CD0 are
% taken from geom_SI here, weight and area are set per case below
aeroModels = cell(1, numel(aeroCases));
for ia = 1:numel(aeroCases)
    aeroModels{ia} = AeroModel(geom_SI, ...
        liftSource = aeroCases(ia).liftSource, ...
        dragSource = aeroCases(ia).dragSource, ...
        airfoil = airfoil, ...
        wingBodySim = wingBodySim, ...
        CLmaxKnockdown = CLmaxKnockdown);
    disp(aeroModels{ia});
end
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
        fprintf("\n<strong>Analysis of case ""%s"":</strong>\n", caseResults(ir).name);
        fprintf("Max CL is %.4f\n", aero.CLmax);
        caseResults(ir).aero = aero;
        caseResults(ir).W = W_SI;
        % Stall speed, speed at CLMax where L = W
        caseResults(ir).vStall = PerformanceUtils.stallSpeed(W_SI, rho_SI, S_SI, aero.CLmax); % m/s
        fprintf("Stall speed (%s) is %.2f ft/s\n", caseResults(ir).name, caseResults(ir).vStall * ft_per_m);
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
    PerformanceUtils.printPowerState(PStateTakeoff);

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
        PerformanceUtils.printPowerState(PStateClimb);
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
    PerformanceUtils.printPowerState(PStateCruise);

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
        PerformanceUtils.printPowerState(PStateMax);
    end

    %% 6v) Battery energy by mode
    fprintf("\n<strong>Battery Energy by Mode</strong>\n");
    modeNames = ["Takeoff", "Climb", "Cruise", "Max speed"];
    modeDurations = [tTakeoff, tClimb, durationCruise, durationMaxSpeed]; % s
    modePBattery = [PStateTakeoff.PBattery, PStateClimb.PBattery, PStateCruise.PBattery, PStateMax.PBattery]; % W
    modeEnergy = zeros(size(modeNames)); % Wh
    for k = 1:numel(modeNames)
        modeEnergy(k) = PerformanceUtils.phaseEnergy(modePBattery(k), 1, modeDurations(k));
        fprintf("  %-10s %8.1f s %8.1f W %9.3f Wh\n", modeNames(k), modeDurations(k), modePBattery(k), modeEnergy(k));
    end
    fprintf("  %-10s %8s   %8s   %9.3f Wh\n", "Total", "", "", sum(modeEnergy));
    caseResults(ir).modes = struct("name", modeNames, "duration", modeDurations, "PBattery", modePBattery, "energyWh", modeEnergy);

end








%% 6v) Banking Speed & Thrust Analysis

%% 6vi) Pitch-up Speed & Thrust Analysis

%% 6vii) Descent Speed & Thrust Analysis

%% 6viii) Landing Speed & Thrust Analysis

%% 7i-7viii) Calculate Power Consumption by Mode
% i) Takeoff

% ii) Climb

% iii) Cruise

% iv) Max speed

% v) Banking

% vi) Pitch-up

% vii) Descent

% viii) Landing








% Get power usage, continuous current, and capacity estimates
% Eventually, go through OpPhases and determine expected total power
% required and phase duration to get total Ah requirement of power plant
% for each phase, use that to size power plant's final form
% At first, just estimate based on a estimated total mission time and
% flying at cruise for that whole time with a design factor of 1.2
DF = 1.2; % design factor for required capacity of power plant
tMission = 5 * 60; % min to s
% Get power required to cruise
PShaftArrayValidCruise = PShaftArray(:, maskHasNonzero);
% Calculates total, so already accounts for number of motors/propellers.
% Account for DF and tMission later.
PShaftCruise = interp1(vArrayValidCruise(sub2ind(size(vArrayValidCruise), rowIdx, 1:numel(rowIdx))), PShaftArrayValidCruise(sub2ind(size(PShaftArrayValidCruise), rowIdx, 1:numel(rowIdx))), vCruise);
fprintf("Total required shaft power is %.2f W\n", PShaftCruise);
% PShaft is pre propeller losses, but post motor losses, which can be found
% by dividing PA / Pe / numMotors and seeing it's very close to equal to
% PShaft
% To go in reverse and count what power we actually need to provide from
% the power plant to run the propellers like this we need to get power
% losses in the motors, and power losses in the ESCs. Since PShaft is
% already accounting for power in both propellers, keep them lumped. This
% is a fair assumption because both motors are the same, and both ESCs will
% be the same. First, back-calculate power losses from motors
% Will need no load current, Io, at cruise, and EMF at cruise
EMFCruise = RPMCruise / motorPropAssy.motor.kv;
% Io technically changes with voltage, but just going to estimate motor's
% rated Io as constant
noLoadLosses = EMFCruise * motorPropAssy.motor.I_o;
% To get winding losses, need current in motor and then can use motor/shaft power
% Need to use per-motor shaft power though, right now it's lumped, so
% divide by numMotors. Gives per-motor current
IMotorCruise = PShaftCruise ./ numMotors / EMFCruise + motorPropAssy.motor.I_o;
% Then get per motor windinglosses
windingLosses = IMotorCruise^2 * motorPropAssy.motor.R;
% Then bring numMotors back in to get lumped motor losses
PLossesMotors = (noLoadLosses + windingLosses) * numMotors;
% Define new term, PPropulsion, which will keep track of total power required for propulsion system. Then add PLossesMotor to that new PPropulsion term
PPropulsion = PShaftCruise + PLossesMotors;
% Next, find power losses from ESCs. Again, assuming 1 ESC per motor, and
% that each is identical
% Voltage going into motor can be equated to the EMF that rotates the shaft
% plus that which is lost across the motor windings due to internal
% resistance
VMotorCruise = EMFCruise + IMotorCruise * motorPropAssy.motor.R;
% Throttle is basically the fraction of battery voltage that the motor
% voltage is set to
throttleCruise = VMotorCruise / motorPropAssy.perfData.(bc).V;
% Can get current supplied by battery by noting that the current through
% the motor, whose change is resisted by its inductance, is always "going
% through" the ESC, the MOSFETs effecting the PWM. However, current from
% the battery is only going through the ESC during the throttling duty
% cycle, and the two currents are related by that factor:
IBatteryCruise = IMotorCruise * throttleCruise * numMotors;
PLossesESCs = PPropulsion * (1/esc.eta - 1);
% And add those power losses to the total power budget, PPropulsion. Also,
% now account for DF and calculate capacity with tMission. This capacity
% would be the total mAh of capacity in the power plant that are estimated
% to be consumed by the propulsion system
PPropulsion = (PPropulsion + PLossesESCs) * DF; % W
fprintf("Nominal estimated power consumption of propulsion system with design factor of %.2f: %.2f W\n", DF, PPropulsion);
capacityPropulsion = IBatteryCruise * tMission / 3600 * 1000 * DF; % mAh
fprintf("Required power plant capacity for propulsion system with design factor of %.2f over mission duration of %.1f min (%.0f s): %.2f mAh\n", DF, tMission / 60, tMission, capacityPropulsion);
% Estimate nominal power draw from control system- start with receiver,
% then do servos
%% ---- In future, add functionality for accounting for receiver analytically ---- %%
% Archer R10+
% https://www.getfpv.com/radios/receivers/frsky-archer-r10-2-4ghz-receiver.html
WReceiver = 0.013; % kg
IReceiver = 0.1; % A
VReceiver = esc.VBEC;
PReceiver = IReceiver * VReceiver;
capacityReceiver = IReceiver * tMission / 3600 * 1000; % mAh
%% ---------------------------------------------------------------------------- %%
% Estimate of nominal power draw from control system servos
%% ---- In future, add functionality for accounting for servos analytically ---- %%
% Adrien's estimations based on some assumptions and conservative estimates
% 1. 8 servos. 2 high torque, 4 medium torque, 2 micro servos (torque
%   values not mentioned)
% 2. 5 minute mission
% 3. 85% BEC efficiency per ESC
% 4. 20% duty cycle for high and medium torque servos (control surfaces,
%   landing gear) and 5% for micro servos (payload release mechanism)
% 5. Servos at 6V
% Intial estimate of 0.61 Wh, conservative estimate due to limited
% information and potentially unforseeable additional required control
% surface manipulation, buff to 1 Wh
EnergyServos = 1; % Wh
VServos = 6; % V
% Convert to power. First conver to W-s, then to W
PServos = EnergyServos * 3600 / tMission;
% Get average continuous current draw to control system (servos)
IServos = PServos / VServos;
% Get total additional required capacity in mAh
capacityServos = IServos * tMission / 3600 * 1000; % Convert second term from Ah to mAh
%% ---------------------------------------------------------------------------- %%
PControls = PReceiver + PServos;
fprintf("Nominal estimated power consumption of control system with design factor of %.2f: %.2f W\n", DF, PControls);
capacityControls = (capacityReceiver + capacityServos) * DF; % mAh
fprintf("Required power plant capacity for control system with design factor of %.2f over mission duration of %.1f min (%.0f s): %.2f mAh\n", DF, tMission / 60, tMission, capacityControls);
PNet = PPropulsion + PControls;
fprintf("Net estimated power consumption with design factor of %.2f: %.2f W\n", DF, PNet);
capacityNet = (capacityPropulsion + capacityControls);
fprintf("Net required power plant capacity with design factor of %.2f over mission duration of %.1f min (%.0f s): %.2f mAh\n", DF, tMission / 60, tMission, capacityNet);

% Get power plant rating, W/lbf (power plant capability per unit weight of
% vehicle)
% Total weight of power plant
%% ---- In future, add functionality for accounting for battery analytically ---- %%
% Spektrum 2200 mAh 3S 30C LiPOo
% https://www.horizonhobby.com/product/spektrum-11.1v-2200mah-3s-30c-smart-g2-lipo-battery-ic3/SPMX223S30.html
WBattery = 0.225; % kg
capacityBattery = 2200; % mAh
CRateBattery = 30; % Charge/discharge rate, C or 1/hr
fprintf("Battery capacity is %.1f mAh\n", capacityBattery);
%% ---------------------------------------------------------------------------- %%
% Used estimate weights from Meeks' slides for 2 high torque servos, 4
% "general use" servos, and 2 micro servos
WServos = 2 * 2.35 + 4 * 1.55 + 2 * 0.4; % oz
WPowerPlant = (motorPropAssy.W + esc.W) * numMotors * 35.274 + WServos + WReceiver * 35.274 + WBattery * 35.274; % Converts kg to oz for motor, prop, the receiver term, and the battery term
fprintf("Power plant weighs %.2f oz\n", WPowerPlant);
ICapability = CRateBattery * capacityBattery / 1000; % mA to A
fprintf("Max possible current draw is %.2f A\n", ICapability);
PCapability = ICapability * motorPropAssy.perfData.(bc).V; % W
fprintf("Power plant capability is %.2f W\n", PCapability);
powerPlantRating = PCapability / W; % W/lbf
fprintf("Power plant rating is %.2f W/lbf\n", powerPlantRating);

% Estimate endurance
finalChargePct = 30; % what pct of full charge to not take battery lower than so as not to damage it permanently
effectiveCapacityBattery = capacityBattery * (1 - finalChargePct / 100) / 1000; % convert from mAh to Ah
% Get net current in A
INominal = capacityNet / 1000 / tMission * 3600;
enduranceNominal = effectiveCapacityBattery / INominal * 60; % min
fprintf("Endurance is %.1f min\n", enduranceNominal);