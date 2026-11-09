%% CASPER - one-leg simulation viewer
% 1. Build and run the simulation (see sim/README.md). It writes sim/output/*.csv
% 2. Run this script (F5). It animates the leg and then plots the foot path.
%
% The leg is drawn from the TRUE motor angles of the fake motors, and the foot is
% computed here in MATLAB, independently of kinematics.cpp. So if the C++ maths
% and this drawing disagree, something is wrong in one of them.

playback_speed = 1;     % 1 = real time, 0.5 = slow motion, 4 = fast

here = fileparts(mfilename('fullpath'));
out  = fullfile(here, '..', 'sim', 'output');
T = readtable(fullfile(out, 'leg_sim.csv'), 'TextType', 'string');
G = readtable(fullfile(out, 'geometry.csv'));

half = G.motor_spacing / 2;  L1 = G.upper;  L2 = G.lower;

% knees and foot from the true joint angles
a  = deg2rad(T.a_true_deg);  b = deg2rad(T.b_true_deg);
kA = [-half + L1*cos(a), L1*sin(a)];
kB = [ half + L1*cos(b), L1*sin(b)];
foot = five_bar_foot(kA, kB, L2);

%% ---------------- animation ----------------
fig = figure('Name', 'CASPER one leg', 'Color', 'w', 'Position', [100 100 1100 500]);

ax1 = subplot(1, 2, 1); hold(ax1, 'on'); axis(ax1, 'equal'); grid(ax1, 'on');
set(ax1, 'YDir', 'reverse');               % y points DOWN, like in the robot code
reach = L1 + L2;
xlim(ax1, [-reach reach] * 0.8);  ylim(ax1, [-20 reach + 10]);
xlabel(ax1, 'x [mm] (forward)');  ylabel(ax1, 'y [mm] (down)');
yline(ax1, G.stand_y, ':', 'stand height', 'Color', [0.5 0.5 0.5]);
targets = unique([T.target_x T.target_y], 'rows');
plot(ax1, targets(:,1), targets(:,2), 'x', 'Color', [0.85 0.33 0.1], 'MarkerSize', 8, ...
     'DisplayName', 'targets sent to the leg');
trail = plot(ax1, NaN, NaN, '-', 'Color', [0 0.45 0.74 0.5], 'DisplayName', 'foot path');
upper = plot(ax1, NaN, NaN, '-o', 'LineWidth', 4, 'Color', [0.2 0.2 0.2], 'MarkerFaceColor', 'k');
lower = plot(ax1, NaN, NaN, '-o', 'LineWidth', 3, 'Color', [0.47 0.67 0.19], 'MarkerFaceColor', 'w');
plot(ax1, [-half half], [0 0], 's', 'MarkerSize', 12, 'MarkerFaceColor', [0.3 0.3 0.8], ...
     'Color', [0.3 0.3 0.8], 'DisplayName', 'motors');
legend(ax1, [trail, findobj(ax1, 'DisplayName', 'targets sent to the leg'), ...
             findobj(ax1, 'DisplayName', 'motors')], 'Location', 'southoutside');
info = title(ax1, '');

ax2 = subplot(1, 2, 2); hold(ax2, 'on'); grid(ax2, 'on');
plot(ax2, T.t_s, T.a_true_deg, 'LineWidth', 1.5, 'DisplayName', 'motor A (\theta_1)');
plot(ax2, T.t_s, T.b_true_deg, 'LineWidth', 1.5, 'DisplayName', 'motor B (\theta_2)');
xlabel(ax2, 'time [s]');  ylabel(ax2, 'joint angle [deg]');
legend(ax2, 'Location', 'best');  title(ax2, 'Joint angles (true)');
cursor = xline(ax2, 0, 'k-', 'HandleVisibility', 'off');

for i = 1:height(T)
    if ~isvalid(fig), return; end
    set(upper, 'XData', [kA(i,1) -half NaN half kB(i,1)], 'YData', [kA(i,2) 0 NaN 0 kB(i,2)]);
    set(lower, 'XData', [kA(i,1) foot(i,1) kB(i,1)],      'YData', [kA(i,2) foot(i,2) kB(i,2)]);
    set(trail, 'XData', foot(1:i,1), 'YData', foot(1:i,2));
    info.String = sprintf('t = %.2f s   %s   cmd: %s', T.t_s(i), T.state(i), T.command(i));
    cursor.Value = T.t_s(i);
    drawnow limitrate;
    if i < height(T), pause((T.t_s(i+1) - T.t_s(i)) / playback_speed); end
end

%% ---------------- foot path during the step test ----------------
walk = T.state == "WALK";
if any(walk)
    figure('Name', 'Foot path during WALK', 'Color', 'w');
    hold on; axis equal; grid on; set(gca, 'YDir', 'reverse');
    plot(foot(walk,1), foot(walk,2), '.-', 'DisplayName', 'actual foot (from true angles)');
    plot(T.foot_believed_x(walk), T.foot_believed_y(walk), '--', ...
         'DisplayName', 'foot the robot believes (C++ FK)');
    wt = unique([T.target_x(walk) T.target_y(walk)], 'rows');
    plot(wt(:,1), wt(:,2), 'x', 'MarkerSize', 10, 'LineWidth', 1.5, 'DisplayName', 'targets');
    xlabel('x [mm]'); ylabel('y [mm] (down)'); legend('Location', 'best');
    title('Step test: target vs actual foot path');
end

%% ---------------- helper ----------------
function foot = five_bar_foot(kA, kB, L2)
% Both lower links have length L2 and meet at the foot: intersect two circles
% around the knees and keep the solution further down (larger y).
    d   = kB - kA;
    len = vecnorm(d, 2, 2);
    h   = sqrt(max(L2^2 - (len/2).^2, NaN));      % NaN if the knees are too far apart
    mid = (kA + kB) / 2;
    n   = [-d(:,2) d(:,1)] ./ len;                % unit normal to the knee-knee line
    p1  = mid + h .* n;
    p2  = mid - h .* n;
    pick = p1(:,2) >= p2(:,2);
    foot = p2;  foot(pick,:) = p1(pick,:);
end
