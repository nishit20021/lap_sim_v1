%% Stage 2: Closed-Circuit Lap Sim with Motor Torque-Speed Curve & Gearing
clear; clc;

% 1. Load Stage 2 vehicle/powertrain parameters and Stage 1 track layout
params;                   % Loads struct `p` from stage2/params.m
run('../stage1/ckt.m');   % Loads `ds`, `kappa_signed`, `x`, `y` from stage1

use_drag = true;          % true = include aero drag & rolling resistance

%% 2. Prepare 2-Lap Curvature Array (for Flying Lap)
kappa_1lap = abs(kappa_signed);        % Solver only needs magnitude |kappa|
N_lap      = length(kappa_1lap);
kappa      = [kappa_1lap, kappa_1lap]; % Stitch 2 laps back-to-back
N          = length(kappa);

%% 3. Step 1: Lateral Grip Speed Limit (Also Capped by Motor Redline)
v_limit = zeros(1, N);
for i = 1:N
    if kappa(i) == 0
        v_limit(i) = p.v_redline;      % Straights capped at motor redline
    else
        v_corner   = sqrt(p.mu * p.g / kappa(i));
        v_limit(i) = min(v_corner, p.v_redline);
    end
end

%% 4. Step 2: Forward Pass (Acceleration with Real Motor Curve)
v_fwd    = zeros(1, N);
v_fwd(1) = v_limit(end);

for i = 1:N-1
    v = v_fwd(i);
    
    % --- Stage 2 Powertrain Model (6-Step Chain) ---
    omega_wheel = v / p.r_wheel;              % 1. Wheel angular speed (rad/s)
    omega_motor = omega_wheel * p.G;          % 2. Motor shaft speed (rad/s)
    
    % 3 & 4. Motor torque from constant-torque / constant-power curve
    if omega_motor >= p.omega_max
        T_motor = 0;                          % Hit redline: no more push
    elseif omega_motor <= p.omega_base
        T_motor = p.T_max;                    % Constant-torque region
    else
        T_motor = p.P / omega_motor;          % Constant-power (field weakening)
    end
    
    T_wheel = T_motor * p.G * p.eta_drive;    % 5. Wheel torque (N*m)
    F_motor = T_wheel / p.r_wheel;            % 6. Tractive force at tyre (N)
    % -----------------------------------------------
    
    % Actual drive force = smaller of tyre grip or motor push
    F_drive = min(p.F_trac, F_motor);
    
    % Aerodynamic drag + rolling resistance
    if use_drag
        F_res = 0.5 * p.rho * p.CdA * v^2 + p.Crr * p.m * p.g;
    else
        F_res = 0;
    end
    
    a_accel    = (F_drive - F_res) / p.m;
    v_next     = sqrt(max(v^2 + 2 * a_accel * ds, 0));
    v_fwd(i+1) = min(v_next, v_limit(i+1));
end

%% 5. Step 3: Backward Pass (Braking — Unchanged from Stage 1)
v_bwd    = zeros(1, N);
v_bwd(N) = v_limit(N);

for i = N:-1:2
    v = v_bwd(i);
    
    F_brake = p.mu * p.m * p.g;               % All 4 wheels brake
    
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

fprintf('--- Stage 2 Flying Lap (m = %.0f kg, G = %.2f, use_drag = %d) ---\n', ...
        p.m, p.G, use_drag);
fprintf('Track length:  %.1f m\n', s_lap(end));
fprintf('Lap time:      %.3f s\n', lap_time);
fprintf('Peak speed:    %.2f m/s (%.1f km/h) | Redline: %.2f m/s\n', ...
        max(v_lap), max(v_lap)*3.6, p.v_redline);
fprintf('Min speed:     %.2f m/s (%.1f km/h)\n', min(v_lap), min(v_lap)*3.6);
fprintf('Avg speed:     %.2f m/s (%.1f km/h)\n', ...
        s_lap(end)/lap_time, (s_lap(end)/lap_time)*3.6);
fprintf('Start vs End:  %.2f m/s -> %.2f m/s\n', v_lap(1), v_lap(end));

%% 7. Plot 1: Tractive Force vs. Vehicle Speed (Motor Curve vs. Tyre Grip)
v_grid = linspace(0, p.v_redline, 300);
F_mot_curve = zeros(size(v_grid));

for j = 1:length(v_grid)
    om_m = (v_grid(j) / p.r_wheel) * p.G;
    if om_m <= p.omega_base
        Tm = p.T_max;
    else
        Tm = p.P / om_m;
    end
    F_mot_curve(j) = (Tm * p.G * p.eta_drive) / p.r_wheel;
end
F_actual_curve = min(p.F_trac, F_mot_curve);

figure('Name', 'Stage 2: Tractive Effort Curve');
plot(v_grid, F_mot_curve, '--c', 'LineWidth', 1.5); hold on;
yline(p.F_trac, '--r', 'LineWidth', 1.5);
plot(v_grid, F_actual_curve, 'w', 'LineWidth', 2.2);
xline(p.v_base, ':y', 'LineWidth', 1.2);
xlabel('Vehicle Speed v (m/s)');
ylabel('Longitudinal Wheel Force (N)');
title(sprintf('Tractive Effort vs. Speed (G = %.2f, m = %.0f kg)', p.G, p.m));
legend({'Motor Force F_{motor}', 'Tyre Grip Ceiling F_{trac}', ...
        'Actual Drive Force min(F_{trac}, F_{motor})', 'Base Speed v_{base}'}, ...
        'Location', 'northeast');
grid on;

%% 8. Plot 2: Closed-Circuit Speed Profile & Curvature
figure('Name', 'Stage 2: Speed Profile');

subplot(2, 1, 1);
plot(s_lap, v_f_lap, '--c', 'LineWidth', 1.0); hold on;
plot(s_lap, v_b_lap, '--r', 'LineWidth', 1.0);
plot(s_lap, v_lap,   'w',   'LineWidth', 2.0);
yline(p.v_redline, ':y', 'LineWidth', 1.2);
ylabel('Speed (m/s)');
title(sprintf('Stage 2 Flying Lap (Lap Time = %.3f s, G = %.2f)', lap_time, p.G));
legend({'Forward (Accel)', 'Backward (Brake)', 'Final Speed', 'Motor Redline'}, ...
       'Location', 'northeast');
grid on;

subplot(2, 1, 2);
plot(s_lap, k_lap, 'm', 'LineWidth', 1.5);
xlabel('Distance s (m)');
ylabel('Curvature \kappa (1/m)');
title('Track Curvature');
grid on;

%% 9. Plot 3: 2D Telemetry Map Colored by Speed
figure('Name', 'Stage 2: 2D Telemetry Map');
scatter(x(1:end-1), y(1:end-1), 25, v_lap * 3.6, 'filled'); hold on;
plot(x(1), y(1), 'ws', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
axis equal; grid on;
cb = colorbar;
cb.Label.String = 'Speed (km/h)';
colormap(jet);
xlabel('X (m)');
ylabel('Y (m)');
title('Stage 2: 2D Closed Circuit Map Colored by Speed');