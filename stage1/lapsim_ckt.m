%% Stage 1: Modular Closed-Circuit Lap Time Simulator (lapsim_ckt.m)
clear; clc;

% 1. Load car parameters and track geometry from separate files
params;   % Loads struct `p`
ckt;      % Loads `ds`, `kappa_signed`, `x`, `y`

use_drag = true;  % true = include aero drag & rolling resistance

%% 2. Prepare 2-Lap Curvature Array (for Flying Lap)
kappa_1lap = abs(kappa_signed);       % Solver only needs magnitude |kappa|
N_lap      = length(kappa_1lap);
kappa      = [kappa_1lap, kappa_1lap]; % Stitch 2 laps back-to-back
N          = length(kappa);

%% 3. Step 1: Lateral Grip Speed Limit
v_limit = zeros(1, N);
for i = 1:N
    if kappa(i) == 0
        v_limit(i) = 100;
    else
        v_limit(i) = sqrt(p.mu * p.g / kappa(i));
    end
end

%% 4. Step 2: Forward Pass (Acceleration)
v_fwd    = zeros(1, N);
v_fwd(1) = v_limit(end);

for i = 1:N-1
    v = v_fwd(i);
    
    F_trac  = p.mu * p.driven_fraction * p.m * p.g;
    F_motor = p.P / max(v, 0.1);
    F_drive = min(F_trac, F_motor);
    
    if use_drag
        F_res = 0.5 * p.rho * p.CdA * v^2 + p.Crr * p.m * p.g;
    else
        F_res = 0;
    end
    
    a_accel    = (F_drive - F_res) / p.m;
    v_next     = sqrt(max(v^2 + 2 * a_accel * ds, 0));
    v_fwd(i+1) = min(v_next, v_limit(i+1));
end

%% 5. Step 3: Backward Pass (Braking)
v_bwd    = zeros(1, N);
v_bwd(N) = v_limit(N);

for i = N:-1:2
    v = v_bwd(i);
    
    F_brake = p.mu * p.m * p.g;
    
    if use_drag
        F_res = 0.5 * p.rho * p.CdA * v^2 + p.Crr * p.m * p.g;
    else
        F_res = 0;
    end
    
    a_brake    = (F_brake + F_res) / p.m;
    v_prev     = sqrt(v^2 + 2 * a_brake * ds);
    v_bwd(i-1) = min(v_prev, v_limit(i-1));
end

%% 6. Step 4: Extract Lap 2 (Flying Lap) & Print Summary
v_final_all = min(v_fwd, v_bwd);

idx2    = (N_lap + 1) : N;
s_lap   = (0 : N_lap - 1) * ds;
v_lap   = v_final_all(idx2);
v_f_lap = v_fwd(idx2);
v_b_lap = v_bwd(idx2);
k_lap   = kappa(idx2);

v_avg    = 0.5 * (v_lap(1:end-1) + v_lap(2:end));
lap_time = sum(ds ./ v_avg);

fprintf('--- Closed-Circuit Flying Lap (use_drag = %d) ---\n', use_drag);
fprintf('Track length:  %.1f m\n', s_lap(end));
fprintf('Lap time:      %.3f s\n', lap_time);
fprintf('Peak speed:    %.2f m/s (%.1f km/h)\n', max(v_lap), max(v_lap)*3.6);
fprintf('Min speed:     %.2f m/s (%.1f km/h)\n', min(v_lap), min(v_lap)*3.6);
fprintf('Avg speed:     %.2f m/s (%.1f km/h)\n', s_lap(end)/lap_time, (s_lap(end)/lap_time)*3.6);
fprintf('Start vs End:  %.2f m/s -> %.2f m/s\n', v_lap(1), v_lap(end));

%% 7. Plot 1: Speed Profile & Track Curvature
figure('Name', 'Closed-Circuit Speed Profile');

subplot(2, 1, 1);
plot(s_lap, v_f_lap, '--c', 'LineWidth', 1.0); hold on;
plot(s_lap, v_b_lap, '--r', 'LineWidth', 1.0);
plot(s_lap, v_lap,   'w',   'LineWidth', 2.0);
ylabel('Speed (m/s)');
title(sprintf('Closed-Circuit Flying Lap (Lap Time = %.3f s)', lap_time));
legend({'Track Centreline', 'Start / Finish', 'Direction'}, 'Location', 'best');

subplot(2, 1, 2);
plot(s_lap, k_lap, 'm', 'LineWidth', 1.5);
xlabel('Distance s (m)');
ylabel('Curvature \kappa (1/m)');
title('Track Curvature');
grid on;

%% 8. Plot 2: Closed 2D Track Map Colored by Speed
% Note: x and y from ckt.m have 1 extra point (the leading 0), so we use 1:end-1
figure('Name', '2D Telemetry Map');
scatter(x(1:end-1), y(1:end-1), 25, v_lap * 3.6, 'filled'); hold on;
plot(x(1), y(1), 'ws', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
axis equal; grid on;
cb = colorbar;
cb.Label.String = 'Speed (km/h)';
colormap(jet);
xlabel('X (m)');
ylabel('Y (m)');
title('2D Closed Circuit Map Colored by Speed');