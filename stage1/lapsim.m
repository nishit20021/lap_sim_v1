%% Stage 1: Distance-Domain Point-Mass Lap Time Simulator (lapsim.m)
clear; clc;

% 1. Load baseline car parameters from params.m
params;

% Simulation settings
ds       = 0.1;    % Distance step (m) - smaller = closer to hand calc
use_drag = false;  % false = verify hand calc | true = include aero drag & Crr

%% 2. Define the Track: [length_m, radius_m]
% Use Inf for a straight (in MATLAB, 1/Inf = 0 curvature)
segments = [
    75, Inf;   % 75 m straight from the start line
    10, 9      % 9 m radius corner at the end
];

% Convert segments into 1D arrays of curvature (kappa) and distance (s)
kappa = [];
for k = 1:size(segments, 1)
    seg_len = segments(k, 1);
    seg_R   = segments(k, 2);
    n_steps = round(seg_len / ds);
    kappa   = [kappa, ones(1, n_steps) * (1 / seg_R)];
end

N = length(kappa);
s = (0:N-1) * ds;  % Distance array (m)

%% 3. Step 1: Corner Grip Speed Limit at Every Point
v_limit = zeros(1, N);
for i = 1:N
    if kappa(i) == 0
        v_limit(i) = 100; % High cap on straights (above car top speed)
    else
        v_limit(i) = sqrt(p.mu * p.g / abs(kappa(i)));
    end
end

%% 4. Step 2: Forward Pass (Maximum Acceleration)
v_fwd    = zeros(1, N);
v_fwd(1) = 0;  % Standing start (0 m/s)

for i = 1:N-1
    v = v_fwd(i);
    
    % Drive force = smaller of tyre grip or motor power
    F_trac  = p.mu * p.driven_fraction * p.m * p.g;
    F_motor = p.P / max(v, 0.1); % Avoids divide-by-zero at v = 0
    F_drive = min(F_trac, F_motor);
    
    % Resistance forces (aero drag + rolling resistance)
    if use_drag
        F_res = 0.5 * p.rho * p.CdA * v^2 + p.Crr * p.m * p.g;
    else
        F_res = 0;
    end
    
    a_accel = (F_drive - F_res) / p.m;
    
    % Distance-domain kinematics: v_next^2 = v^2 + 2 * a * ds
    v_next = sqrt(max(v^2 + 2 * a_accel * ds, 0));
    
    % Cap by next point's corner speed limit
    v_fwd(i+1) = min(v_next, v_limit(i+1));
end

%% 5. Step 3: Backward Pass (Maximum Braking)
v_bwd    = zeros(1, N);
v_bwd(N) = v_limit(N); % End at the corner's speed limit (11.12 m/s)

for i = N:-1:2
    v = v_bwd(i);
    
    % All 4 wheels brake (independent of driven_fraction)
    F_brake = p.mu * p.m * p.g;
    
    % Drag and rolling resistance HELP slow the car down
    if use_drag
        F_res = 0.5 * p.rho * p.CdA * v^2 + p.Crr * p.m * p.g;
    else
        F_res = 0;
    end
    
    a_brake = (F_brake + F_res) / p.m;
    
    % Walking backward: speed BEFORE braking was higher
    v_prev = sqrt(v^2 + 2 * a_brake * ds);
    
    % Cap by previous point's corner speed limit
    v_bwd(i-1) = min(v_prev, v_limit(i-1));
end

%% 6. Step 4: Combine Passes & Compute Time
v_final = min(v_fwd, v_bwd);

% Step time = ds / average speed across each step
v_avg    = 0.5 * (v_final(1:end-1) + v_final(2:end));
dt       = ds ./ v_avg;
lap_time = sum(dt);

% Extract key straight metrics
[v_peak, idx_peak] = max(v_final);
s_accel = s(idx_peak);
s_brake = 75 - s_accel;

fprintf('use_drag = %d\n', use_drag);
fprintf('Peak speed:       %.2f m/s\n', v_peak);
fprintf('Accel distance:   %.2f m\n', s_accel);
fprintf('Braking distance: %.2f m\n', s_brake);
fprintf('Corner speed:     %.2f m/s\n', v_final(end));
fprintf('Total time:       %.3f s\n', lap_time);

%% 7. Plot the Speed Profile
figure;
plot(s, v_fwd, '--b', 'LineWidth', 1.2); hold on;
plot(s, v_bwd, '--r', 'LineWidth', 1.2);
plot(s, v_final, 'k', 'LineWidth', 2.2);
xlabel('Distance s (m)');
ylabel('Speed v (m/s)');
title('Stage 1 Lap Sim: 75 m Straight into 9 m Corner');
legend('Forward (Accel)', 'Backward (Brake)', 'Final Speed (min)', 'Location', 'south');
grid on;