
clear; clc;

% Load baseline parameters struct `p` from params.m
params;

% Simulation settings
use_drag = false;   % false = no drag/Crr | true = include aero drag & Crr
dt       = 0.001;   % Time step (s)

% Initial conditions (standing start)
v = 0;              % Speed (m/s)
s = 0;              % Distance covered (m)
t = 0;              % Elapsed time (s)

% Constant tyre traction limit (N)
F_trac = p.mu * p.driven_fraction * p.m * p.g;

% Step forward in time until distance reaches 75 m
while s < 75
    % Motor force drops as P/v; max(v, 0.1) prevents dividing by zero at start
    F_motor = p.P / max(v, 0.1);

    % Actual drive force is the smaller of tyre grip or motor power
    F_drive = min(F_trac, F_motor);

    % Aerodynamic drag + rolling resistance
    if use_drag
        F_res = 0.5 * p.rho * p.CdA * v^2 + p.Crr * p.m * p.g;
    else
        F_res = 0;
    end

    % Newton's second law: a = F_net / m
    a = (F_drive - F_res) / p.m;

    % Update speed, distance, and time (Euler integration)
    v = v + a * dt;
    s = s + v * dt;
    t = t + dt;
end

% Print results
fprintf('use_drag = %d | 75 m Time: %.3f s | End Speed: %.2f m/s\n', use_drag, t, v);