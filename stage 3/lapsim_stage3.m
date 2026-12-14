%% Stage 3: Closed-Circuit Lap Time, Battery Energy & Regen Simulator
clear; clc;

% 1. Load Stage 3 parameters and reuse Stage 1 closed circuit
params;
run('../stage1/ckt.m');   % Loads `ds`, `kappa_signed`, `x`, `y`

use_drag  = true;
use_regen = true;         % Toggle regenerative braking ON/OFF to compare savings

%% 2. Prepare 2-Lap Curvature Array (for Flying Lap)
kappa_1lap = abs(kappa_signed);
N_lap      = length(kappa_1lap);
kappa      = [kappa_1lap, kappa_1lap];
N          = length(kappa);

%% 3. Step 1: Grip & Motor Redline Speed Limit
v_limit = zeros(1, N);
for i = 1:N
    if kappa(i) == 0
        v_limit(i) = p.v_redline;
    else
        v_limit(i) = min(sqrt(p.mu * p.g / kappa(i)), p.v_redline);
    end
end

%% 4. Step 2: Forward Pass (Acceleration with Motor Torque-Speed Curve)
v_fwd    = zeros(1, N);
v_fwd(1) = v_limit(end);

for i = 1:N-1
    v = v_fwd(i);
    
    % Motor shaft speed (rad/s) and torque-speed envelope
    omega_m = (v * p.G) / p.r_wheel;
    if omega_m <= p.omega_base
        T_motor = p.T_max;
    else
        T_motor = p.P / omega_m;
    end
    
    F_motor = (T_motor * p.G * p.eta_drive) / p.r_wheel;
    F_drive = min(p.F_trac, F_motor);
    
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

%% 6. Step 4: Extract Flying Lap (Lap 2) & Integrate Battery Energy
v_final_all = min(v_fwd, v_bwd);
idx2        = (N_lap + 1) : N;
s_lap       = (0 : N_lap - 1) * ds;
v_lap       = v_final_all(idx2);
track_len   = N_lap * ds;

% Step-by-step time, acceleration, and electrical power
dt_step     = zeros(1, N_lap - 1);
P_batt_kW   = zeros(1, N_lap - 1);   % + = discharging battery, - = charging (regen)
E_step_J    = zeros(1, N_lap - 1);

for i = 1:N_lap - 1
    v1 = v_lap(i);
    v2 = v_lap(i+1);
    v_avg = 0.5 * (v1 + v2);
    
    dt_step(i) = ds / v_avg;
    a_actual   = (v2^2 - v1^2) / (2 * ds);
    
    if use_drag
        F_res = 0.5 * p.rho * p.CdA * v_avg^2 + p.Crr * p.m * p.g;
    else
        F_res = 0;
    end
    
    % Net longitudinal wheel force required for this step
    F_wheel_net = p.m * a_actual + F_res;
    
    if F_wheel_net >= 0
        % DRIVING / CRUISING: Battery supplies mechanical power / total efficiency
        P_mech       = F_wheel_net * v_avg;
        P_elec_W     = P_mech / p.eta_total;
    else
        % BRAKING: Recover energy if regen is enabled
        F_brake_total = -F_wheel_net;
        if use_regen
            % Motor speed & max regen force available
            omega_m = (v_avg * p.G) / p.r_wheel;
            if omega_m <= p.omega_base
                T_regen_max = p.T_max;
            else
                T_regen_max = p.P / omega_m;
            end
            F_motor_regen = (T_regen_max * p.G) / p.r_wheel;
            
            % Cap regen force by: total braking needed, brake bias fraction, driven traction, motor limit, & BMS power limit
            F_regen_bms   = p.P_regen_max / max(v_avg * p.eta_total, 0.1);
            F_regen       = min([F_brake_total, p.regen_frac * F_brake_total, p.F_trac, F_motor_regen, F_regen_bms]);
            
            P_elec_W      = -(F_regen * v_avg * p.eta_total);
        else
            P_elec_W      = 0;
        end
    end
    
    P_batt_kW(i) = P_elec_W / 1000;
    E_step_J(i)  = P_elec_W * dt_step(i);
end

lap_time = sum(dt_step);

% Energy totals per lap (Wh)
E_drive_Wh = sum(E_step_J(E_step_J > 0)) / 3600;
E_regen_Wh = -sum(E_step_J(E_step_J < 0)) / 3600;
E_net_Wh   = E_drive_Wh - E_regen_Wh;

% 22 km Endurance Scaling
n_laps_endurance = p.d_endurance / track_len;
E_endurance_kWh  = (E_net_Wh * n_laps_endurance) / 1000;
soc_used_pct     = (E_endurance_kWh / p.E_pack_kWh) * 100;
soc_rem_pct      = 100 - soc_used_pct;

%% 7. Print Energy & Endurance Summary
fprintf('--- Stage 3: Flying Lap & 22 km Endurance Energy Budget ---\n');
fprintf('Track Length:         %.1f m (%.2f laps for 22 km)\n', track_len, n_laps_endurance);
fprintf('Lap Time:             %.3f s\n', lap_time);
fprintf('Drive Energy / Lap:   %.2f Wh\n', E_drive_Wh);
fprintf('Regen Energy / Lap:   %.2f Wh (%.1f%% recovered)\n', E_regen_Wh, (E_regen_Wh / E_drive_Wh)*100);
fprintf('Net Energy / Lap:     %.2f Wh (%.3f kWh)\n', E_net_Wh, E_net_Wh/1000);
fprintf('22 km Net Energy:     %.2f kWh\n', E_endurance_kWh);
fprintf('Pack Capacity:        %.2f kWh -> Remaining SoC: %.1f%%\n', p.E_pack_kWh, soc_rem_pct);

%% 8. Plot Speed, Battery Power & Cumulative Energy Across the Lap
s_mid     = s_lap(1:end-1) + ds/2;
E_cum_Wh  = cumsum(E_step_J) / 3600;

figure('Name', 'Stage 3: Lap Power & Energy Trace');

subplot(3, 1, 1);
plot(s_lap, v_lap, 'w', 'LineWidth', 2.0);
ylabel('Speed (m/s)');
title(sprintf('Stage 3 Flying Lap (Time = %.3f s | Net Energy = %.2f Wh/lap)', lap_time, E_net_Wh));
grid on;

subplot(3, 1, 2);
plot(s_mid, P_batt_kW, 'c', 'LineWidth', 1.6); hold on;
yline(0, '--r', 'LineWidth', 1.0);
ylabel('Battery Power (kW)');
title('Battery Power (+ Discharge / - Regen Charging)');
grid on;

subplot(3, 1, 3);
plot(s_mid, E_cum_Wh, 'g', 'LineWidth', 1.8);
xlabel('Distance s (m)');
ylabel('Cumulative Energy (Wh)');
title('Cumulative Net Energy Consumption Over 1 Lap');
grid on;