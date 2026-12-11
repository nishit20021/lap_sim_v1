%% Closed 2D Formula Student Circuit Definition & Plot (ckt.m)
%clear; clc;

ds = 0.2;  % Distance step (m)

% Track segments: [length_m, radius_m]  (Inf = straight)
% Corner arc length = Radius * angle_in_radians (90 deg = pi/2, 180 deg = pi)
segments = [
    100,        Inf;   % 1. Main straight (100 m, East)
    9 * pi,     9;     % 2. 180-deg tight hairpin left (R = 9 m)
    40,         Inf;   % 3. Mid straight (40 m, West)
    12 * pi/2,  12;    % 4. 90-deg right (R = 12 m)
    10,         Inf;   % 5. Short kink straight (10 m, North)
    12 * pi/2,  12;    % 6. 90-deg left (R = 12 m)
    36,         Inf;   % 7. Back straight (36 m, West)
    26 * pi,    26     % 8. 180-deg fast sweeper left (R = 26 m)
    ];

% Turn directions: 0 = straight, +1 = left, -1 = right
turn_dir = [0, 1, 0, -1, 0, 1, 0, 1];

% Build signed curvature array (kappa = turn_dir / R)
kappa_signed = [];
for k = 1:size(segments, 1)
    n_steps      = round(segments(k, 1) / ds);
    kappa_signed = [kappa_signed, ones(1, n_steps) * (turn_dir(k) / segments(k, 2))];
end

% Integrate heading angle (theta) and 2D coordinates (x, y)
theta = cumsum(kappa_signed * ds);
x     = [0, cumsum(cos(theta) * ds)];
y     = [0, cumsum(sin(theta) * ds)];

% Print track summary
fprintf('Total track length: %.1f m\n', length(kappa_signed) * ds);
fprintf('Closure error:      %.2f m\n', hypot(x(end) - x(1), y(end) - y(1)));

% Plot 2D circuit map
figure('Name', '2D Circuit Layout');
plot(x, y, 'w-', 'LineWidth', 3); hold on;
plot(x(1), y(1), 'ws', 'MarkerSize', 10, 'MarkerFaceColor', 'g'); % Start/Finish
quiver(x(1), y(1), 15, 0, 0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.8); % Direction
axis equal; grid on;
xlabel('X (m)');
ylabel('Y (m)');
title('Closed 2D Formula Student Circuit');
legend({'Track Centreline', 'Start / Finish', 'Direction'}, 'Location', 'best');