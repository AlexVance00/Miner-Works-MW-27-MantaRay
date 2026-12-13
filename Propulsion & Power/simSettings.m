function settings = simSettings()
% Settings for runEnduranceSim.m: which component configurations to run,
% and the aircraft, mission and analysis inputs they all share.
%
% Configurations
%   Entry k of every array in settings.configs makes configuration k. The
%   arrays are paired by index, not combined, so they all need the same
%   number of entries. Each configuration's servos are one cell of the
%   servo cell arrays: that configuration's servo configs, how many of each,
%   and their duty cycles
% -------------------------------------------------------------------------
% Dependencies
%   1) The config names below must exist in config/*Configs.txt
% -------------------------------------------------------------------------
% Comments
%   1) Section numbers in the comments are those of simulateConfiguration.m
%   2) Everything outside settings.configs applies to every configuration
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github), partially with Claude
% Opus 5.5 (Medium)
% -------------------------------------------------------------------------

%% Configurations
% Each is a config name in the matching config/*Configs.txt file
settings.configs.airfoil = "e193r3";
settings.configs.motor = "Cobra_C3510_16";
settings.configs.propeller = "APC_10x5E";
settings.configs.ESC = "Aerostar_RVS_G2_40A"; % was Aerostar_RVS_G2_30A
settings.configs.wingBody = "VSPAERO_v6"; % only read if an aeroCases entry uses it
settings.configs.receiver = "FrSky_Archer_R10Plus";
settings.configs.battery = "LiperiorEndurance_6000mAh_3S_80C";
% Servos: one cell per configuration. Entries in each: 2 control surface, 1
% bay door, 1 payload release, 1 front LG steering
settings.configs.servos = {["MG996R", "MG90S", "MG90S", "MG90S"]};
settings.configs.servoCounts = {[2, 1, 1, 1]}; % how many of each servo
settings.configs.servoDutyCycles = {[0.05, 0.01, 0.01, 0.01]}; % fraction of time each is under load

%% Aircraft, mission and analysis inputs
% Aircraft geometry and weights
settings.b = 90;              % span, in
settings.S = 6.69;            % planform area, ft^2
settings.WAirframe = 105;     % weight with payload but without any prop or power system
                              % component, oz. Their weights are added in section 2
settings.Wp = 9.5;            % payload weight, oz
settings.e = 0.67;            % Oswald efficiency factor
settings.CD0 = 0.06;          % Parasite drag coefficient

% Propulsion settings
settings.numMotors = 2;
settings.installedThrustLosses = 20; % percent of prop thrust lost to the installation
% true: apply installedThrustLosses. false: no thrust losses
settings.flagApplyThrustLosses = true;

% true: calibrate the whole chain from the ESC input to the prop (ESC, motor
% and wiring together) to the motor's bench test with this prop. false:
% config values of R and I_o with the estimated ESC efficiency. Run both ways
% to compare
settings.flagCalibratePowertrain = true;

% true: surface plots of excess thrust and power for every case (section 5)
settings.flagMakeExcessSurfPlots = false;

% Aero source cases. Each entry is one aero model, and section 4 runs every
% aero model against every weight case. Comment lines in/out to choose what
% to run.
%   liftSource: "airfoil" (finite-wing lift curve from the airfoil, CLmax
%       from the airfoil's max 2D cl) or "wingBody" (simulated wing-body table)
%   dragSource: "estimate" (CD0 + CL^2/(pi e AR) from the inputs above),
%       "wingBodyCD0" (simulated CD0(CL) + induced drag from e), or
%       "wingBody" (simulated total CD)
settings.aeroCases = struct("liftSource", {}, "dragSource", {});
settings.aeroCases(end+1) = struct("liftSource", "airfoil",     "dragSource", "estimate");
% settings.aeroCases(end+1) = struct("liftSource", "airfoil",     "dragSource", "wingBodyCD0");
% settings.aeroCases(end+1) = struct("liftSource", "airfoil",     "dragSource", "wingBody");
% settings.aeroCases(end+1) = struct("liftSource", "wingBody", "dragSource", "estimate");
% settings.aeroCases(end+1) = struct("liftSource", "wingBody", "dragSource", "wingBodyCD0");
settings.aeroCases(end+1) = struct("liftSource", "wingBody", "dragSource", "wingBody");
% Turn whole groups of aero cases on/off. Airfoil cases use the wing-body
% sim for neither lift nor drag. Any case that uses it for either one
% (including mixed cases) is a wing-body case
settings.flagRunAirfoilCases = false;
settings.flagRunWingBodyCases = true;
% Factor applied to the airfoil's max 2D cl to get CLmax (1 = no knockdown).
% Doesn't affect the simulated CLmax
settings.CLmaxKnockdown = 1;
% Minimum cruise speed as a multiple of stall speed. If max L/D cruise is
% slower than this, cruise is bumped up to this multiple of vStall
settings.minCruiseToStallRatio = 1.3; % was 1.5
% Altitude above the ground that the climb ends at, ft. Climb time is the
% time to gain whatever height the takeoff transition doesn't already give
settings.operatingAltitude = 200; % ft
% Durations of the modes whose time isn't calculated (takeoff, climb,
% descent and landing times come from their analyses)
settings.durationCruise = 567; % s
settings.durationMaxSpeed = 120; % s
settings.durationTurning = 60; % s, total time spent turning, placeholder
settings.tPayloadDrop = 465; % s after the start of takeoff that the payload is dropped, placeholder
settings.turnBankAngleDeg = 45; % deg, bank angle of the level turn used for the turning power
% Level turns (source [2])
settings.nMaxStructural = 3; % structural load factor limit, placeholder
settings.flagPlotTurnRate = false; % plot turn rate vs speed (stall to max speed) for each case, marks corner speed

% Descent (6vi) and landing (6vii), after source [2] sec. 17.9. Anything
% here that isn't set in stone is up to the designer
settings.descentAngleDeg = 5; % deg, steady descent flight path angle asked for. If the
                              % airframe can't hold it unpowered (needs less drag than it
                              % has), it glides at its own idle angle instead
settings.descentSpeedRatio = 1.4; % descent speed / Vstall
settings.hObstacleLanding = 20; % ft, obstacle height cleared on approach (source [2]: 50 ft for FAR 23), placeholder
settings.approachAngleDeg = 3; % deg, approach flight path angle (source [2]: usually 3 deg)
settings.approachSpeedRatio = 1.3; % approach speed / Vstall
settings.flareSpeedRatio = 1.23; % flare speed / Vstall (source [2])
settings.touchdownSpeedRatio = 1.15; % touchdown speed / Vstall (source [2])
settings.tFreeRoll = 1; % s, free roll after touchdown before braking, no deceleration (source [2])
settings.muLandingRoll = 0.04; % ground friction coefficient on rollout. Source [2]: 0.3 to 0.5 with wheel brakes
settings.CLLandingRoll = 0.3; % CL on the ground during rollout (aircraft on its wheels), placeholder
settings.CLTakeoffRoll = 0.3; % CL on the ground during the takeoff roll (aircraft on its wheels), placeholder
% Reverse thrust (ESC supports it)
settings.flagReverseThrust = false; % include reverse thrust during the braking roll
settings.reverseThrustFraction = 0.4; % reverse thrust as a fraction of max forward thrust at the same speed,
                                      % placeholder (reversed props are inefficient). Assumes the motor
                                      % runs at full throttle in reverse, so battery power is that of max forward thrust
% Drag paddles on landing, modeled as flat plates normal to the flow
settings.flagDragPaddles = false; % deploy drag paddles during the landing rollout
settings.flagDragPaddlesOnApproach = false; % also deploy them during approach and flare (needs flagDragPaddles)
settings.SDragPaddles = 0.25; % ft^2, total frontal area of all paddles, placeholder
settings.CDPaddleFlat = 1.2; % drag coefficient of a flat plate normal to the flow, based on its own area
settings.dCLDragPaddles = 0; % change in CL from paddles (negative for downforce), placeholder. 0 gives no credit for downforce

% Power plant and control system (sections 7 and 9)
settings.DF = 1.05; % design factor on the mission energy, used by the capacity check and endurance (was 1.2)
settings.finalChargePct = 20; % percent of full charge kept in reserve, so the battery isn't damaged (was 30)
settings.VServos = 6; % V, servo supply voltage
settings.numBECsToReceiver = 1; % ESC BECs plugged into the receiver, which powers the servos.
                               % Usually 1: two BECs in parallel can fight each other
settings.etaBEC = 0.85; % efficiency of the BEC feeding the receiver and servos (from Adrien's assumptions)

% Calculation trace
settings.flagCalcTrace = true; % true: write every calculation (equation, values subbed in,
                                % result) to a trace file next to the results, for checking the math by hand

% Atmospheric properties
settings.rho = 0.0023769; % Sea level air density from source [1], slug/ft^3

end
