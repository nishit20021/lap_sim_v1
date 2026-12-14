%% Stage 2: Formula Bharat EV Vehicle & Powertrain Parameters (SI Units)

%% 1. Baseline Vehicle & Track Parameters (carried over from Stage 1)
p.m               = 217;     % Total mass: car + driver (kg)
p.mu              = 1.4;     % Tyre friction coefficient (constant, no downforce)
p.g               = 9.81;    % Gravity (m/s^2)
p.P               = 80000;   % Peak motor power (W) -> 80 kW rules cap
p.driven_fraction = 1.0;     % 1.0 = AWD (upper bound), 0.5 = RWD placeholder
p.rho             = 1.2;     % Air density (kg/m^3)
p.CdA             = 1.0;     % Drag area (m^2)
p.Crr             = 0.015;   % Rolling resistance coefficient
p.R_skidpad       = 9.125;   % Official FS skidpad centreline radius (m)

%% 2. Stage 2: Motor & Drivetrain Parameters (Formula Student EV Placeholders)
% Representative single-motor axial-flux specs (e.g., Emrax 228 HV class)
p.T_max     = 230;     % Peak motor shaft torque (N*m)
p.RPM_max   = 5500;    % Motor redline speed (RPM)
p.G         = 3.5;     % Final drive gear ratio (single-stage reduction)
p.r_wheel   = 0.203;   % Tyre outer radius (m) -> 16-inch FS tyre
p.eta_drive = 0.92;    % Drivetrain mechanical efficiency (chain/gearbox)

%% 3. Derived Powertrain Limits (Auto-Calculated)
p.omega_max   = p.RPM_max * (2 * pi / 60);              % Motor redline (rad/s)
p.omega_base  = p.P / p.T_max;                          % Motor base speed (rad/s)
p.RPM_base    = p.omega_base * (60 / (2 * pi));         % Motor base speed (RPM)

p.v_base      = (p.omega_base * p.r_wheel) / p.G;       % Car speed at base RPM (m/s)
p.v_redline   = (p.omega_max  * p.r_wheel) / p.G;       % Car top speed at redline (m/s)

p.F_trac      = p.mu * p.driven_fraction * p.m * p.g;   % Tyre grip ceiling (N)
p.F_motor_max = (p.T_max * p.G * p.eta_drive) / p.r_wheel; % Max low-speed wheel force (N)