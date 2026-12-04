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
% 6) Calculate speed and thrust required for these operation modes both WITH and WITHOUT payload(s):
%   i) Takeoff
%   ii) Climb
%   iii) Cruise
%   iv) Max speed
%   v) Banking
%   vi) Pitch-up
%   vii) Descent
%   viii) Landing
% 7) Calculate power consumption for each of the 8 modes both WITH and WITHOUT payload(s):
%   i) Takeoff
%   ii) Climb
%   iii) Cruise
%   iv) Max speed
%   v) Banking
%   vi) Pitch-up
%   vii) Descent
%   viii) Landing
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
% (adrienh01 on Github)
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

% Flag for overriding airfoil coefficient data and using simulated full
% wing-body data (for alpha, CD, CL, CD0, & LOverD)
flagUseSimulated3DCoeffData = true;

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
propellerConfigName = "APC_8x6E";
ESCConfigName = "Aerostar_RVS_G2_30A";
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
% Weight only enters through stall speed (the lower bound of the speed
% sweep) and the required side (CL, trim angle of attack, CD, drag). Thrust
% and power available (T, P, Pe vs v and RPM) don't depend on payload. Each
% case below runs the same PerformanceUtils steps with its own weight.
% PerformanceUtils works in SI, so convert here. These are the same
% conversion factors used elsewhere in this script
S_SI = S / ft_per_m^2;                % ft^2 to m^2
rho_SI = rho * N_per_lbf * ft_per_m^4;  % slug/ft^3 to kg/m^3
% Get a from a0, e, and AR, then CLMax. Neither depends on weight
% [a, CLMax] = PerformanceUtils.liftCurve(a0, e, AR, max(alphaDataPoscl), alpha_L0); % a in 1/rad
liftCurveData = PerformanceUtils.getLiftCurveData(airfoil, geom);
a = liftCurveData.a;
CLMax = liftCurveData.CLMax;
fprintf("Max CL is %.4f\n", CLMax);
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
for ic = 1:numel(weightCases)
    % Because each case's weight is input in lbf, must be converted to N
    % when pulled out to be used with other SI quantities
    W_SI = weightCases(ic).W * N_per_lbf; % lbf to N
    weightCaseResults(ic).name = weightCases(ic).name;
    fprintf("\n<strong>Analysis of case ""%s"":</strong>\n", weightCaseResults(ic).name);
    weightCaseResults(ic).W = W_SI;
    % Stall speed, speed at CLMax where L = W
    weightCaseResults(ic).vStall = PerformanceUtils.stallSpeed(W_SI, rho_SI, S_SI, CLMax); % m/s
    fprintf("Stall speed (%s) is %.2f ft/s\n", weightCaseResults(ic).name, weightCaseResults(ic).vStall * ft_per_m);
    % Thrust available and power available, from vStall through vPropMax
    % for each RPM block. Each column is a different RPM, first column
    % lowest, last highest
    weightCaseResults(ic).available = PerformanceUtils.thrustPowerAvailable(motorPropAssy, bc, weightCaseResults(ic).vStall, vCount, ...
        numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    % Thrust required (drag) and power required at those speeds
    geomCase = geom_SI;
    geomCase.W = W_SI;
    weightCaseResults(ic).req = PerformanceUtils.thrustPowerRequired(weightCaseResults(ic).available.v, geomCase, rho_SI, a, alpha_L0);
    % Excess thrust and power, negative values set to 0
    weightCaseResults(ic).excess = PerformanceUtils.excessThrustPower(weightCaseResults(ic).available, weightCaseResults(ic).req);
    % Report RPM blocks. vPropMax doesn't depend on weight, so only print it once
    for R = 1:numel(weightCaseResults(ic).available.RPM)
        if ic == 1
            fprintf("Max propeller airspeed is %.2f ft/s for %d RPM\n", weightCaseResults(ic).available.vPropMax(R) * ft_per_m, weightCaseResults(ic).available.RPM(R));
        end
        % Blocks whose max speed is below stall speed are skipped
        if ~weightCaseResults(ic).available.valid(R)
            warning("Stall speed %.2f ft/s was greater than max propeller speed %.2f ft/s for %d RPM (%s): ignoring data\n", weightCaseResults(ic).vStall * ft_per_m, weightCaseResults(ic).available.vPropMax(R) * ft_per_m, weightCaseResults(ic).available.RPM(R), weightCaseResults(ic).name);
        end
    end
end

%% 5) Surfplots for T and P, available and required, vs v and RPM
% Settable flag to plot next portion
fprintf("\n<strong>Checking whether to make excess T and P surfplots...</strong>\n\n");
if flagMakeExcessSurfPlots
    PerformanceUtils.plotExcess(weightCaseResults, speedUnit = "ft/s");
    disp("Surfplot gen. flag enabled, plots made");
else
    disp("Surfplot gen. flag disabled, plots skipped");
end

for ic = 1:numel(weightCases)
    thisWeightCaseName = weightCaseResults(ic).name;
    W_SI = weightCaseResults(ic).W; % N
    % The sections below for different modes still use the
    % earlier variable names, for the payload case, in ft/s, N, and W. Unpack
    % each case into those names, keeping only the RPM columns that were valid
    % propResults will be different depending on the weightCase
    propResults = weightCaseResults(ic);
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
    %% 6i) Takeoff Speed & Thrust Analysis
    fprintf("\n<strong>Takeoff Analysis (%s)</strong>\n", thisWeightCaseName);






    
    % Assumption from Raymer [2]
    vTakeoff = vStall * 1.1; % ft/s

    % fric. coeff. during ground roll (firm dirt, Raymer [2])
    muGroundroll = 0.04; % ground-roll friction coefficient
    % SR is 3*vTakeoff (rotation distance for ~1 s rotation, Raymer [2])
    SR = 3 * abs(vTakeoff); % ft  (rotation-segment distance)
    
    CLTakeoff = CLMax;
    % Simple estimate of CD during ground roll (parabolic polar at CLTakeoff).
    % Replace with a ground-effect polar later if available.
    CDTakeoff = CD0 + CLTakeoff.^2 ./ (pi * e * AR);
    
    % Average dynamic pressure at ~0.7 Vto (standard conceptual-design practice)
    qAvgGroundroll = 0.5 .* rho .* (0.7 .* vTakeoff).^2; % lbf/ft^2
    
    % Use the highest available thrust near takeoff speed (last valid RPM column, lowest speed)
    % or interpolate; here we take the max available thrust at the lowest speed point as a
    % conservative / high-thrust estimate for sizing.
    TAGroundroll = max(TAArray(1, :)); % N (total, both motors)
    
    TW = (TAGroundroll ./ N_per_lbf) ./ W; % T/W in consistent force units (lbf)
    KA = TW - muGroundroll - (CDTakeoff - muGroundroll.*CLTakeoff) .* (qAvgGroundroll .* S ./ W);
    
    g0 = 32.174; % ft/s^2
    accelGroundroll = KA .* g0; % ft/s^2
    
    SG = vTakeoff.^2 ./ (2 .* accelGroundroll); % ft  (0 → Vto)
    SG = SG + SR; % total ground-roll distance
    tGroundroll = vTakeoff ./ accelGroundroll; % s   (acceleration segment)
    tTakeoff = tGroundroll + 1; % rough total ground time (incl. ~1 s rotation)
    
    % Power state at takeoff speed (SI units for the utility)
    PStateGroundroll = PerformanceUtils.powerState(motorPropAssy, bc, ...
        vTakeoff ./ ft_per_m, TAGroundroll, esc, ...
        numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    
    fprintf("Ground roll (%s):\n", thisWeightCaseName);
    fprintf("  vTakeoff          = %.2f ft/s\n", vTakeoff);
    fprintf("  T available       = %.3f lbf\n", TAGroundroll ./ N_per_lbf);
    fprintf("  SG (accel+rotate) = %.1f ft\n", SG);
    fprintf("  tTakeoff          = %.2f s\n", tTakeoff);
    if PStateGroundroll.feasible
        fprintf("  RPM / throttle    = %.0f / %.1f %%\n", PStateGroundroll.RPM, PStateGroundroll.throttle.*100);
    else
        fprintf("  Power state infeasible at this thrust/speed\n");
    end

    % No obstacle clearance segment. Transition ends when steady climb is established.
    % CL during transition estimated as 0.9*CLTakeoff (common Raymer-style reduction after liftoff).
    % Prefer the highest-climb-angle speed from the hodograph provided it is still ≥ 1.2 Vstall.
    
    vClimbMin = 1.2 .* vStall; % ft/s
    
    

    % From the hodograph block that already exists just above (or paste the hodograph
    % calculation here if you prefer to keep everything together)
    %   gammay, vVertical, vHorizontal, idxvHorizontal already computed
    
    % --- Hodograph data (no plotting) ---
    % Requires: W (N), and the arrays you already extracted
    
    % Ensure we stay inside the mathematical domain of asin
    sinGammay = max(min(TExcessArray ./ W_SI, 1), -1);
    gammay = asin(sinGammay); % rad
    
    vVertical = vArray .* sin(gammay); % vertical speed (ft/s)
    vHorizontal = vArray .* cos(gammay); % horizontal speed (ft/s)
    
    % Optional: also keep the corresponding AoA and airspeed
    alphaClimb = alphaTrimArray; % rad (or convert to deg if preferred)
    vClimb = vArray; % true airspeed (ft/s)
    
    % --- Useful scalars (per RPM column) ---
    [ROC_max, idxvVertical] = max(vVertical, [], 1); % max rate of climb
    [gammayMax, idxvHorizontal] = max(gammay, [], 1); % max climb angle
    
    % Prioritize shortest climb distance to cruise height
    vClimb = vClimb(idxvHorizontal);
    alphaClimb = alphaClimb(idxvHorizontal);

    % Check climb speed vs. stall speed
    climbToStallRatio = vClimb ./ vStall;
    
    % If you only care about one “vClimb”, decide which you want:
    % vClimb = V_Vx;   % shortest distance
    % vClimb = V_Vy;   % fastest altitude gain (time)
    % Select vClimb: use the max-gamma speed if it meets the 1.2 Vstall floor, otherwise the floor
    if exist('idxvHorizontal','var') && ~isempty(idxvHorizontal)
        vClimbHodograph = vArray(idxvHorizontal);    % may be a vector (one per RPM)
        % Take the best (highest gamma) that is still ≥ vClimbMin
        maskValidVClimb = vClimbHodograph >= vClimbMin;
        if any(maskValidVClimb)
            [~, idxMaxGammay] = max(gammay(maskValidVClimb));
            vClimb = vClimbHodograph(maskValidVClimb);
            vClimb = vClimb(idxMaxGammay);
            gammayClimb = gammay(maskValidVClimb);
            gammayClimb = gammayClimb(idxMaxGammay);
            alphaClimb  = alphaTrimArray(idxvHorizontal(maskValidVClimb));
            alphaClimb  = alphaClimb(idxMaxGammay);
        else
            vClimb = vClimbMin;
            gammayClimb = NaN; % will be recomputed below from force balance
            alphaClimb = NaN;
        end
    else
        vClimb = vClimbMin;
        gammayClimb = NaN;
        alphaClimb = NaN;
    end
    
    CLClimb = 0.9 .* CLTakeoff;
    
    % If we did not inherit a good gamma from the hodograph, compute it from excess thrust
    % at the chosen climb speed (simple steady-climb approximation)
    if isnan(gammayClimb)
        % Interpolate available thrust at vClimb (use highest RPM column as representative)
        T_at_climb = interp1(vArray(:,end), TAArray(:,end), vClimb, "linear", "extrap");
        D_at_climb = 0.5 * rho * vClimb^2 * S * (CD0 + CLClimb^2 / (pi*e*AR));  % lbf
        sinG       = ((T_at_climb / N_per_lbf) - D_at_climb) / W;
        gammayClimb = asin(max(min(sinG, 1), -1));
    end
    
    % Angle of attack for CLClimb (finite-wing)
    alphaClimb = CLClimb / a + alpha_L0;             % rad  (a and alpha_L0 already available)
    
    % Required thrust to sustain this climb angle
    D_climb   = 0.5 * rho * vClimb^2 * S * (CD0 + CLClimb^2 / (pi*e*AR));  % lbf
    T_req_cl  = D_climb + W * sin(gammayClimb);       % lbf
    T_req_cl_N = T_req_cl * N_per_lbf;                % N for powerState
    
    % Power state
    PState_cl = PerformanceUtils.powerState(motorPropAssy, bc, ...
        vClimb / ft_per_m, T_req_cl_N, esc, ...
        numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    
    fprintf("Transition / climb (%s):\n", thisWeightCaseName);
    fprintf("  vClimb            = %.2f ft/s  (%.2f × Vstall)\n", vClimb, vClimb/vStall);
    fprintf("  gammayClimb       = %.2f deg\n", gammayClimb * 180/pi);
    fprintf("  alphaClimb        = %.2f deg\n", alphaClimb * 180/pi);
    fprintf("  CLClimb          = %.3f\n", CLClimb);
    fprintf("  T required        = %.3f lbf\n", T_req_cl);
    if PState_cl.feasible
        fprintf("  RPM / throttle    = %.0f / %.1f %%\n", PState_cl.RPM, PState_cl.throttle*100);
    else
        fprintf("  Power state infeasible at this thrust/speed\n");
    end







    



    
    


    %% 6ii) Climb Speed & Thrust Analysis
    fprintf("\n<strong>Climb Analysis (%s)</strong>\n", thisWeightCaseName);

    %% 6iii) Cruise Speed & Thrust Analysis
    fprintf("\n<strong>Cruise Analysis (%s)</strong>\n", thisWeightCaseName);
    % Besides level flight, cruise is also at zero acceleration. Find at what
    % RPM this vcruise value is close to the speed at which TExcess becomes
    % zero
    % Finds, in each column of TExcessArray, the first row index where those
    % values reach 0
    % Can assume all columns will eventually reach zero
    [~, rowIdx] = max(TExcessArray == 0, [], 1);
    % First argument, vArray with the complicated index, it just finds what
    % number element in vArray, from 1 through the total number of elements in
    % vArray, each index in rowIdx corresponds to. The index values in rowIdx
    % are already organized by column, each column's value represents the index
    % in the corresponding column in vArray to pull the value from. They're
    % just not all in the same row, so it has to be more complicated than just
    % finding every column's value in vArray for a given row- that row changes
    % for each column
    % Also, only look at vArray's columns that actually contain a max speed
    % higher than vcruise. Make a temporary vArray for this that ignores those
    % invalid columns
    maskHasNonzero = TExcessArray(1, :) > 0;
    rowIdx = rowIdx(maskHasNonzero);
    vArrayValidCruise = vArray(:, maskHasNonzero);
    % Secondly, can find cruise thrust. Filter the valid values for this
    % array too
    TAArrayValidCruise = TAArray(:, maskHasNonzero);
    % Hold onto these valid speed and TExcess values- they're independent
    % of cruise speed. Find cruise speed- below are two methods. Will need
    % to find RPM and thrust for each

    % Method 1: Find alpha for max cl/cd - maximizes range, min thrust required
    % Can use this equation
    CLCruise = sqrt(pi .* e .* AR .* CD0);
    % and find alphaCruise effective and geometric from it
    alphaCruiseEff = CLCruise ./ a0 + alpha_L0;
    alphaCruiseGeo = CLCruise ./ a + alpha_L0;
    vCruise = sqrt(W * 2 / rho / CLCruise / S);
    % Find ratio of cruise to stall speed
    cruiseToStallRatio = vCruise ./ vStall;
    % Get required thrust via drag
    CDCruise = CD0 + CLCruise.^2 ./ (pi .* e .* AR);
    qCruise = 0.5 .* rho .* vCruise.^2;
    TCruise = CDCruise .* qCruise .* S;
    % Invoking assumption that there is only one motorPropAssy object and
    % only one bc
    PState = PerformanceUtils.powerState(motorPropAssy, bc, vCruise / 3.281, TCruise / 0.224809, esc, numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    RPMCruise = PState.RPM;
    throttleCruise = PState.throttle;
    fprintf("For CD0 method,\n" + ...
            "\tAngle of attack (geometric) = %.2f deg\n" + ...
            "\tAngle of attack (effective) = %.2f deg\n" + ...
            "\tCL is %.4f\n" + ...
            "\tCruise speed = %.2f ft/s\n" + ...
            "\tCruise/Stall speed = %.3f\n" + ...
            "\tThrust is %.4f lbf\n" + ...
            "\tRPMs is %.0f\n" + ...
            "\tThrottle is %.1f %%\n", alphaCruiseGeo * 180 / pi, alphaCruiseEff * 180 / pi, CLCruise, vCruise, cruiseToStallRatio, TCruise, RPMCruise, throttleCruise * 100); % Convert TCruise from N to lbf
    
    % Method 2: Or find CLCruise through effective alpha, where cl/cd is max
    [clcdMax, alphaCruiseIdx] = max(clDataPoscl ./ cdDataPoscl);
    % Effective angle of attack
    alphaCruiseEff = alphaDataPoscl(alphaCruiseIdx);
    CLCruise = a0 * (alphaCruiseEff - alpha_L0);
    % Geometric angle of attack
    alphaCruiseGeo = CLCruise ./ a + alpha_L0;
    vCruise = sqrt(W * 2 / rho / CLCruise / S);
    cruiseToStallRatio = vCruise ./ vStall;
    % Get required thrust via drag
    CDCruise = CD0 + CLCruise.^2 ./ (pi .* e .* AR);
    qCruise = 0.5 .* rho .* vCruise.^2;
    TCruise = CDCruise .* qCruise .* S;
    % Invoking assumption that there is only one motorPropAssy object and
    % only one bc
    PState = PerformanceUtils.powerState(motorPropAssy, bc, vCruise / 3.281, TCruise / 0.224809, esc, numMotors = numMotors, thrustLossFraction = totalThrustLosses);
    RPMCruise = PState.RPM;
    throttleCruise = PState.throttle;
    fprintf("For max cl/cd method,\n" + ...
            "\tCruise angle of attack (geometric) = %.2f deg\n" + ...
            "\tCruise angle of attack (effective) = %.2f deg\n" + ...
            "\tCruise CL is %.4f\n" + ...
            "\tCruise speed = %.2f ft/s\n" + ...
            "\tMax cl/cd = %.4f\n" + ...
            "\tCruise/Stall speed = %.3f\n" + ...
            "\tThrust is %.4f lbf\n" + ...
            "\tRPMs is %.0f\n" + ...
            "\tThrottle is %.1f %%\n", alphaCruiseGeo * 180 / pi, alphaCruiseEff * 180 / pi, CLCruise, vCruise, clcdMax, cruiseToStallRatio, TCruise, RPMCruise, throttleCruise * 100); % Convert TCruise from N to lbf

    %% 6iv) Max Speed Speed & Thrust Analysis
    % Get max speed capability
    % Can assume will be at highest RPM
    vMaxIdx = find(TExcessArray(:, end) > 0, 1, "last");
    vMax = vArray(vMaxIdx, end);
    fprintf("Max speed is %.2f ft/s at max RPM %.0f RPM\n", vMax, motorPropAssy.perfData.Battery3S.RPMmax);
    % Can find max thrust
    TMax = TAArray(vMaxIdx, end);
    fprintf("Max thrust is %.2f lbf\n", TMax * 0.224809); % N to lbf

end

disp("pause");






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
throttleCruise = VMotorCruise / motorPropAssy.perfData.Battery3S.V;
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
PCapability = ICapability * motorPropAssy.perfData.Battery3S.V; % W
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

%% NO PAYLOAD (LOWER WEIGHT)



% %% OUTPUT / CHECK VALUES
% fprintf('\n--- Summary ---\n---------------\n');
% fprintf('Aspect Ratio: %.3f\n', AR);
% fprintf('2D Lift Curve Slope: %.4f 1/deg\n', a0 / 180 * pi);
% fprintf('Finite-Wing Lift Curve Slope: %.4f 1/deg\n', a / 180 * pi);
% fprintf('Airfoil AoA Range: %.2f to %.2f deg\n', min(alphaDataPoscl) * 180 / pi, max(alphaDataPoscl) * 180 / pi);
% fprintf('Airfoil cd Range: %.5f to %.5f\n', min(cdDataPoscl), max(cdDataPoscl));

fprintf("\n<strong>---------- Problem # ----------</strong>\n\n");

    %% Part B
fprintf("\n<strong>Part #</strong>\n");