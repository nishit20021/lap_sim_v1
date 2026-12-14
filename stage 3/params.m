%% Stage 3: Formula Bharat EV Vehicle, Powertrain & Battery Parameters (SI Units)
% Run this script (or call `params;`) to load struct `p` into the Workspace.

%% 1. Baseline Vehicle & Track Parameters
p.m               = 265;     % Total mass: car + driver (kg)
p.mu              = 1.4;     % Tyre friction coefficient (constant, no downforce)
p.g               = 9.81;    % Gravity (m/s^2)
p.P               = 80000;   % Peak motor power (W) -> 80 kW rules cap
p.driven_fraction = 1.0;     % 1.0 = AWD (upper bound), 0.5 = RWD placeholder
p.rho             = 1.2;     % Air density (kg/m^3)
p.CdA             = 1.0;     % Drag area (m^2)
p.Crr             = 0.015;   % Rolling resistance coefficient
p.R_skidpad       = 9.125;   % Official FS skidpad centreline radius (m)

%% 2. Motor & Drivetrain Parameters (carried over from Stage 2)
p.T_max     = 230;     % Peak motor shaft torque (N*m)
p.RPM_max   = 5500;    % Motor redline speed (RPM)
p.G         = 3.5;     % Final drive gear ratio (single-stage reduction)
p.r_wheel   = 0.203;   % Tyre outer radius (m) -> 16-inch FS tyre
p.eta_drive = 0.92;    % Drivetrain mechanical efficiency (chain/gearbox)

%% 3. Stage 3: Electrical Efficiency, Regen & Endurance Battery Parameters
p.eta_motor   = 0.94;    % Average motor electromagnetic efficiency
p.eta_inv     = 0.96;    % Average inverter efficiency
p.regen_frac  = 0.50;    % Max fraction of total braking force allowed via regen (rules/stability cap)
p.P_regen_max = 40000;   % Max battery charging power limit during regen (W) -> 40 kW BMS limit

p.E_pack_kWh  = 7.5;     % Usable battery pack capacity (kWh) - placeholder for 22 km Endurance
p.d_endurance = 22000;   % Formula Bharat Endurance event distance (m) -> 22 km

%% 4. Derived Limits (Auto-Calculated)
p.omega_max   = p.RPM_max * (2 * pi / 60);                    % Motor redline (rad/s)
p.omega_base  = p.P / p.T_max;                                % Motor base speed (rad/s)
p.RPM_base    = p.omega_base * (60 / (2 * pi));               % Motor base speed (RPM)

p.v_base      = (p.omega_base * p.r_wheel) / p.G;             % Car speed at base RPM (m/s)
p.v_redline   = (p.omega_max  * p.r_wheel) / p.G;             % Car top speed at redline (m/s)

p.F_trac      = p.mu * p.driven_fraction * p.m * p.g;         % Tyre grip ceiling (N)
p.F_motor_max = (p.T_max * p.G * p.eta_drive) / p.r_wheel;    % Max low-speed wheel force (N)
p.eta_total   = p.eta_drive * p.eta_motor * p.eta_inv;        % Overall tank-to-wheel efficiency (~0.83)