% Estimates the Reynolds and Mach numbers to run XFLR5 airfoil simulations
% at, from the wing chord and a nominal flight speed, at sea-level standard
% conditions. Run it on its own. Nothing else in the project uses it.
%
% Workflow
%   1) Inputs: chord and nominal speed
%   2) Reynolds number from the kinematic viscosity of air
%   3) Mach number from the speed of sound
% -------------------------------------------------------------------------
% Dependencies
%   None
% -------------------------------------------------------------------------
% Assumptions
%   1) Sea-level standard atmosphere (source [1])
%   2) Chord is the characteristic length for Re
% -------------------------------------------------------------------------
% Comments
%   1) Moved here from section 0 of flightEnvelopeSizer.m
% -------------------------------------------------------------------------
% Sources
%   1) http://www.braeunig.us/space/atmos.htm
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github), partially with Claude
% Opus 5.5 (Medium)
% -------------------------------------------------------------------------

fprintf("<strong>---------- XFLR5 Parameter Estimations ----------</strong>\n\n");

%% 1) Inputs
% Chord, the characteristic length for Re
ic = 12.73; % in
ic = ic / 12; % in to ft
% Nominal flight speed, estimate
u = 50; % ft/s

%% 2) Reynolds number
% Kinematic viscosity nu = mu / rho, sea-level standard atmosphere
% (source [1])
mu = 1.81206E-5; % Pa-s
rho = 1.22500; % kg/m^3
nu = mu / rho; % m^2/s
nu = nu * 10.7639; % m^2/s to ft^2/s
Re = ic * u / nu;

%% 3) Mach number
% Sea-level standard temperature (source [1])
T = 288; % K
T = T * 1.8; % K to deg R
gammay = 1.4; % ratio of specific heats for air
R_air = 1716; % gas constant for air, (lbf-ft)/(slug-deg R)
a = sqrt(gammay * R_air * T); % speed of sound, ft/s
M = u / a;

fprintf("Estimated Reynolds number: %.2f\n", Re);
fprintf("Estimated Mach number: %.5f\n", M);
