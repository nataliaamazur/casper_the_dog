%% CASPER - 3D simulation viewer (no physics)
% 1. Run the 3D simulation (see sim3d/README.md). It writes sim3d/output/*.csv
% 2. Run this script (F5). It animates the robot walking the field.
%
% What you see:
%   - grey legs  = foot on the ground, orange leg = the leg the gait has in the air
%   - green area = the feet that should carry the robot. The black dot is the centre
%     of mass. Dot inside the green area = stable. The area turns RED when the dot is
%     outside: the real robot would tip onto the lifted foot.
%   - blue cone  = the ultrasonic sensor. Yellow = NEAR, red = BLOCKED.
%   - red cylinders = obstacles (they turn dark red while the robot touches one)
%   - solid line = where the robot really walked, dashed = where the mission thinks it is

% Settings (you can also set them in the Command Window before running the script)
if ~exist('playback_speed', 'var'), playback_speed = 10;   end   % 1 = real time, 10 = 10x faster
if ~exist('follow_robot',   'var'), follow_robot   = true; end   % true = camera follows the robot
if ~exist('max_frames',     'var'), max_frames     = inf;  end   % stop early (for testing)

here = fileparts(mfilename('fullpath'));
out  = fullfile(here, '..', 'sim3d', 'output');
T  = readtable(fullfile(out, 'robot_sim.csv'), 'TextType', 'string');
G  = readtable(fullfile(out, 'geometry.csv'));
OB = readtable(fullfile(out, 'obstacles.csv'));
n  = height(T);

% leg points as arrays: P.(name)(row, leg, xyz)   names: ma mb ka kb ft
names = {'ma', 'mb', 'ka', 'kb', 'ft'};
for k = 1:numel(names)
    A = zeros(n, 4, 3);
    for l = 0:3
        A(:, l+1, 1) = T.(sprintf('L%d_%s_x', l, names{k}));
        A(:, l+1, 2) = T.(sprintf('L%d_%s_y', l, names{k}));
        A(:, l+1, 3) = T.(sprintf('L%d_%s_z', l, names{k}));
    end
    P.(names{k}) = A;
end

%% ---------------- figure layout ----------------
fig = figure('Name', 'CASPER 3D simulation', 'Color', 'w', 'Position', [60 60 1400 750]);
try, theme(fig, 'light'); end      % newer MATLAB versions draw dark plots otherwise

ax = subplot(3, 3, [1 2 4 5 7 8]); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
xlabel(ax, 'x [mm]'); ylabel(ax, 'y [mm]'); zlabel(ax, 'z [mm]');
view(ax, -35, 25);

% the ground: a grey sheet over everything the robot visits
pad = 600;
gx = [min(T.x_mm) - pad, max(T.x_mm) + pad];
gy = [min(T.y_mm) - pad, max(T.y_mm) + pad];
patch(ax, gx([1 2 2 1]), gy([1 1 2 2]), [0 0 0 0], [0.93 0.93 0.9], 'EdgeColor', 'none');

% obstacles: cylinders 300 mm high
obst_h = gobjects(height(OB), 1);
for i = 1:height(OB)
    [cx, cy, cz] = cylinder(OB.r_mm(i), 30);
    obst_h(i) = surf(ax, cx + OB.x_mm(i), cy + OB.y_mm(i), cz * 300, ...
                     'FaceColor', [0.85 0.3 0.25], 'EdgeColor', 'none', 'FaceAlpha', 0.8);
end

% paths: real (solid) and what the mission believes (dashed)
true_path    = plot3(ax, NaN, NaN, NaN, '-',  'Color', [0 0.45 0.74], 'LineWidth', 1.5);
mission_path = plot3(ax, NaN, NaN, NaN, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2);

% robot parts, updated every frame
support  = patch(ax, NaN, NaN, NaN, [0.3 0.8 0.3], 'FaceAlpha', 0.35, 'EdgeColor', [0.2 0.6 0.2]);
com_dot  = plot3(ax, NaN, NaN, NaN, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7);
body     = patch(ax, NaN, NaN, NaN, [0.35 0.35 0.45], 'FaceAlpha', 0.85, 'EdgeColor', 'k');
us_cone  = patch(ax, NaN, NaN, NaN, [0.3 0.5 0.95], 'FaceAlpha', 0.25, 'EdgeColor', 'none');
legs_h   = gobjects(4, 1);
for l = 1:4
    legs_h(l) = plot3(ax, NaN, NaN, NaN, '-o', 'LineWidth', 3, 'MarkerSize', 4, 'MarkerFaceColor', 'w');
end
info = title(ax, '');

% time plots on the right, with a cursor that follows the animation
axm = subplot(3, 3, 3); hold(axm, 'on'); grid(axm, 'on');
plot(axm, T.t_s, T.margin_mm, 'Color', [0.2 0.6 0.2]);
yline(axm, 0, 'r-');
ylabel(axm, 'margin [mm]'); title(axm, 'Balance: CoM inside the support (+ = stable)');
ylim(axm, [-60 140]);
cur(1) = xline(axm, 0, 'k-', 'HandleVisibility', 'off');

axu = subplot(3, 3, 6); hold(axu, 'on'); grid(axu, 'on');
us = T.us_cm; us(us < 0) = NaN;                       % -1 = nothing seen
plot(axu, T.t_s, us, '.', 'MarkerSize', 4);
yline(axu, G.obstacle_near_cm, '--', 'NEAR', 'Color', [0.9 0.6 0]);
yline(axu, G.obstacle_blocked_cm, '--', 'BLOCKED', 'Color', [0.85 0.1 0.1]);
ylabel(axu, 'distance [cm]'); title(axu, 'Ultrasonic (filtered)'); ylim(axu, [0 150]);
cur(2) = xline(axu, 0, 'k-', 'HandleVisibility', 'off');

axt = subplot(3, 3, 9); hold(axt, 'on'); grid(axt, 'on');
plot(axt, T.t_s, T.pitch_deg, 'DisplayName', 'pitch (+ nose low)');
plot(axt, T.t_s, T.roll_deg,  'DisplayName', 'roll (+ right low)');
ylabel(axt, 'tilt [deg]'); xlabel(axt, 'time [s]'); legend(axt, 'Location', 'best');
title(axt, 'Body tilt (what the IMU would measure)');
cur(3) = xline(axt, 0, 'k-', 'HandleVisibility', 'off');

%% ---------------- animation ----------------
order = [1 3 4 2];                  % legs around the body: FL, BL, BR, FR (counter-clockwise)
yaw   = deg2rad(T.yaw_deg);
dt    = median(diff(T.t_s));
frame_step = max(1, round(playback_speed * 0.04 / dt));   % about 25 pictures per second
frames = 1:frame_step:n;
frames = frames(1:min(end, max_frames));

for i = frames
    if ~isvalid(fig), return; end

    % body: the 1 m frame, at hip height, built from the 4 hips (middle of each motor pair)
    H  = squeeze((P.ma(i, :, :) + P.mb(i, :, :)) / 2);            % 4 x 3, legs FL FR BL BR
    hf = (H(1, :) + H(2, :)) / 2;  hb = (H(3, :) + H(4, :)) / 2;  % middle front / back hips
    u  = (hf - hb) / norm(hf - hb);                               % unit vector, backwards -> forwards
    v  = (H(1, :) - H(2, :)) / norm(H(1, :) - H(2, :));           % unit vector, right -> left
    m  = (hf + hb) / 2;                                           % middle of the hips
    w  = G.body_width / 2;
    c  = [m + G.body_front * u + w * v;  m - G.body_back * u + w * v; ...
          m - G.body_back  * u - w * v;  m + G.body_front * u - w * v];
    set(body, 'XData', c(:, 1), 'YData', c(:, 2), 'ZData', c(:, 3));

    % legs: motor A -> knee A -> foot <- knee B <- motor B
    for l = 1:4
        pts = [P.ma(i, l, :); P.ka(i, l, :); P.ft(i, l, :); P.kb(i, l, :); P.mb(i, l, :)];
        pts = squeeze(pts);
        col = [0.3 0.3 0.3];
        if T.swing_leg(i) == l - 1, col = [0.95 0.5 0.1]; end
        set(legs_h(l), 'XData', pts(:, 1), 'YData', pts(:, 2), 'ZData', pts(:, 3), 'Color', col);
    end

    % support area: the feet that should carry the robot (all except the swinging one)
    keep = order(order ~= T.swing_leg(i) + 1);
    f = squeeze(P.ft(i, keep, :));
    if T.margin_mm(i) >= 0, sc = [0.3 0.8 0.3]; else, sc = [0.9 0.2 0.2]; end
    set(support, 'XData', f(:, 1), 'YData', f(:, 2), 'ZData', f(:, 3) + 1, 'FaceColor', sc);
    set(com_dot, 'XData', T.com_x_mm(i), 'YData', T.com_y_mm(i), 'ZData', mean(f(:, 3)) + 2);

    % ultrasonic cone: as long as the measured distance, or 1 m if nothing is seen
    sx = T.x_mm(i) + G.us_mount_x * cos(yaw(i));
    sy = T.y_mm(i) + G.us_mount_x * sin(yaw(i));
    len = 1000;
    if T.us_cm(i) > 0, len = T.us_cm(i) * 10; end
    a = yaw(i) + deg2rad(G.us_cone_half_deg) * [-1 1];
    switch T.obstacle(i)
        case "NEAR",    cc = [1 0.8 0.1];
        case "BLOCKED", cc = [0.9 0.15 0.15];
        otherwise,      cc = [0.3 0.5 0.95];
    end
    set(us_cone, 'XData', [sx, sx + len * cos(a)], 'YData', [sy, sy + len * sin(a)], ...
                 'ZData', T.z_mm(i) * [1 1 1], 'FaceColor', cc);

    % obstacles turn dark while touched
    for k = 1:numel(obst_h)
        if T.touching(i), set(obst_h(k), 'FaceColor', [0.45 0.05 0.05]);
        else,             set(obst_h(k), 'FaceColor', [0.85 0.3 0.25]); end
    end

    set(true_path,    'XData', T.x_mm(1:i), 'YData', T.y_mm(1:i), 'ZData', ones(i, 1));
    set(mission_path, 'XData', T.mission_x_m(1:i) * 1000, 'YData', T.mission_y_m(1:i) * 1000, 'ZData', ones(i, 1));

    if follow_robot
        r = 700;
        xlim(ax, T.x_mm(i) + [-r r]); ylim(ax, T.y_mm(i) + [-r r]); zlim(ax, [0 450]);
    else
        xlim(ax, gx); ylim(ax, gy); zlim(ax, [0 450]);
    end

    info.String = sprintf('t = %.1f s   %s   cmd: %s   margin %.0f mm   ultrasonic %s', ...
                          T.t_s(i), T.state(i), T.command(i), T.margin_mm(i), T.obstacle(i));
    for k = 1:3, cur(k).Value = T.t_s(i); end
    drawnow limitrate;
    pause(frame_step * dt / playback_speed);
end

%% ---------------- whole path, seen from above ----------------
f2 = figure('Name', 'CASPER path from above', 'Color', 'w');
try, theme(f2, 'light'); end
hold on; axis equal; grid on;
plot(T.x_mm / 1000, T.y_mm / 1000, '-', 'LineWidth', 1.5, 'DisplayName', 'real path');
plot(T.mission_x_m, T.mission_y_m, '--', 'LineWidth', 1.2, 'DisplayName', 'mission thinks');
th = linspace(0, 2*pi, 60);
for i = 1:height(OB)
    fill(OB.x_mm(i)/1000 + OB.r_mm(i)/1000 * cos(th), OB.y_mm(i)/1000 + OB.r_mm(i)/1000 * sin(th), ...
         [0.85 0.3 0.25], 'EdgeColor', 'none', 'DisplayName', 'obstacle');
end
hit = T.touching == 1;
plot(T.x_mm(hit) / 1000, T.y_mm(hit) / 1000, 'rx', 'DisplayName', 'touching an obstacle');
probe = T.state == "PROBE";
plot(T.x_mm(probe) / 1000, T.y_mm(probe) / 1000, 'k.', 'MarkerSize', 14, 'DisplayName', 'probing');
xlabel('x [m]'); ylabel('y [m]'); legend('Location', 'bestoutside');
title('Real path vs the mission''s estimate');
