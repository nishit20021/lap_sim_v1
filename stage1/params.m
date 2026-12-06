
%% Baseline Formula Student EV Parameters (SI Units)
% Run this script (or call `params;`) to load struct `p` into the workspace.

p.m               = 217;    % Total mass: car + driver (kg)
p.mu              = 1.4;    % Tyre friction coefficient (constant, no downforce)
p.g               = 9.81;   % Gravity (m/s^2)
p.P               = 80000;  % Peak motor power (W) -> 80 kW rules cap
p.driven_fraction = 1.0;    % 1.0 = AWD (upper bound), 0.5 = RWD placeholder
p.rho             = 1.2;    % Air density (kg/m^3)
p.CdA             = 1.0;    % Drag area (m^2)
p.Crr             = 0.015;  % Rolling resistance coefficient
p.R_skidpad       = 9.0;    % Skidpad centreline radius (m)
