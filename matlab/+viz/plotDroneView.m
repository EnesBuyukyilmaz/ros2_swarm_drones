function fig = plotDroneView(loc, varargin)
%PLOTDRONEVIEW est.locateUgv sonucunu cizer.
%
%   viz.plotDroneView(loc)
%   viz.plotDroneView(loc, 'Ahead', 60, 'BodyHalfWidth', 15)
%
%   Sol : drone'un yerel ENU frame'i (orijin = PX4 ref). Yol AprilTag'e
%         sabitlenmis hali (kalin: UGV'nin onundeki kisim), kesikli: sadece
%         GPS'e gore yerlestirilmis hali.
%   Sag : drone merkezli, heading yukari (drone'un gozunden).

opt = inputParser;
opt.addParameter('Ahead', 60);            % UGV'nin onunde gosterilecek yol [m]
opt.addParameter('BodyHalfWidth', 15);    % sag panel yari genisligi [m]
opt.parse(varargin{:});

cPath = [0.85 0.33 0.10];  cDrone = [0.00 0.45 0.74];
cUgv  = [0.47 0.67 0.19];  cGps   = [0.50 0.50 0.50];

P = loc.path.P;  s = loc.path.s;
ahead  = s >= loc.s0 & s <= loc.s0 + opt.Results.Ahead;
behind = s <= loc.s0;

fig = figure('Name', 'Drone view', 'Position', [60 60 1500 700], 'Color', 'w');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');

% ======================= sol: yerel ENU =======================================
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
h = gobjects(0); names = {};
h(end+1) = plot(ax, loc.path.Pgps(1, :), loc.path.Pgps(2, :), '--', 'Color', cGps, 'LineWidth', 1);
names{end+1} = 'yol (sadece GPS)';
plot(ax, P(1, behind), P(2, behind), '-', 'Color', [cPath 0.35], 'LineWidth', 1.5);
h(end+1) = plot(ax, P(1, ahead), P(2, ahead), '-', 'Color', cPath, 'LineWidth', 3);
names{end+1} = 'yol (AprilTag''e sabit), kalan kisim';

dp = loc.drone.p;  L = 4;
h(end+1) = plot(ax, dp(1), dp(2), '^', 'MarkerSize', 11, 'MarkerFaceColor', cDrone, 'MarkerEdgeColor', 'k');
names{end+1} = sprintf('drone (z = %.1f m)', dp(3));
quiver(ax, dp(1), dp(2), L*cos(loc.drone.yaw), L*sin(loc.drone.yaw), 0, 'Color', cDrone, 'LineWidth', 2, 'MaxHeadSize', 0.8);

up = loc.ugv.p;
h(end+1) = plot(ax, up(1), up(2), 's', 'MarkerSize', 11, 'MarkerFaceColor', cUgv, 'MarkerEdgeColor', 'k');
names{end+1} = sprintf('UGV (%s)', strrep(loc.ugv.source, '_', ' '));
quiver(ax, up(1), up(2), L*cos(loc.ugv.yaw), L*sin(loc.ugv.yaw), 0, 'Color', cUgv, 'LineWidth', 2, 'MaxHeadSize', 0.8);
if loc.tagVisible
    h(end+1) = plot(ax, loc.pad(1), loc.pad(2), 'p', 'MarkerSize', 13, 'MarkerFaceColor', [0.93 0.69 0.13], 'MarkerEdgeColor', 'k');
    names{end+1} = 'pad (AprilTag)';
end
h(end+1) = plot(ax, loc.ugvSelf.p(1), loc.ugvSelf.p(2), 'o', 'MarkerSize', 10, 'LineWidth', 1.5, 'MarkerEdgeColor', cGps);
names{end+1} = 'UGV (kendi GPS/EKF)';
if ~isempty(loc.truth)
    h(end+1) = plot(ax, loc.truth.ugv(1), loc.truth.ugv(2), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
    names{end+1} = 'UGV (Gazebo gercek)';
    plot(ax, loc.truth.drone(1), loc.truth.drone(2), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
end
h(end+1) = plot(ax, P(1, loc.idx0), P(2, loc.idx0), 'd', 'MarkerSize', 9, 'MarkerFaceColor', cPath, 'MarkerEdgeColor', 'k');
names{end+1} = sprintf('UGV''nin yoldaki yeri s_0 = %.1f m', loc.s0);

near = abs(s - loc.s0) <= opt.Results.Ahead;   % UGV'nin hem onu hem arkasi
pts = [dp(1:2), up, P(1:2, near)];
pad = 6;
xlim(ax, [min(pts(1, :)) - pad, max(pts(1, :)) + pad]);
ylim(ax, [min(pts(2, :)) - pad, max(pts(2, :)) + pad]);
xlabel(ax, 'x [m]  (dogu)'); ylabel(ax, 'y [m]  (kuzey)');
title(ax, 'drone yerel ENU (orijin = PX4 ref)');
legend(ax, h, names, 'Location', 'bestoutside');

% ======================= sag: drone gozunden (heading yukari) ==================
ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on'); axis(ax2, 'equal');
c = cos(loc.drone.yaw);  sn = sin(loc.drone.yaw);
toBody = @(X) [ -(-sn*(X(1, :) - dp(1)) + c*(X(2, :) - dp(2)));      % sag  (+)
                  c*(X(1, :) - dp(1)) + sn*(X(2, :) - dp(2)) ];     % ileri (+)
B = toBody(P(1:2, :));  Bg = toBody(loc.path.Pgps(1:2, :));
plot(ax2, Bg(1, :), Bg(2, :), '--', 'Color', cGps, 'LineWidth', 1);
plot(ax2, B(1, behind), B(2, behind), '-', 'Color', [cPath 0.35], 'LineWidth', 1.5);
plot(ax2, B(1, ahead), B(2, ahead), '-', 'Color', cPath, 'LineWidth', 3);
plot(ax2, 0, 0, '^', 'MarkerSize', 12, 'MarkerFaceColor', cDrone, 'MarkerEdgeColor', 'k');
quiver(ax2, 0, 0, 0, 3, 0, 'Color', cDrone, 'LineWidth', 2, 'MaxHeadSize', 0.8);
ub = toBody(up);
plot(ax2, ub(1), ub(2), 's', 'MarkerSize', 12, 'MarkerFaceColor', cUgv, 'MarkerEdgeColor', 'k');
yawRel = loc.ugv.yaw - loc.drone.yaw;                   % UGV'nin drone'a gore yonu
quiver(ax2, ub(1), ub(2), -3*sin(yawRel), 3*cos(yawRel), 0, 'Color', cUgv, 'LineWidth', 2, 'MaxHeadSize', 0.8);
if loc.tagVisible
    pb = toBody(loc.pad(1:2));
    plot(ax2, pb(1), pb(2), 'p', 'MarkerSize', 14, 'MarkerFaceColor', [0.93 0.69 0.13], 'MarkerEdgeColor', 'k');
end
w = opt.Results.BodyHalfWidth;
xlim(ax2, [-w w]); ylim(ax2, [-w w]);
xlabel(ax2, 'sag [m]'); ylabel(ax2, 'ileri [m]  (drone burnu)');
title(ax2, sprintf('drone gozunden (heading yukari), UGV hizi %.1f m/s (%s)', loc.speed, loc.controller), ...
      'Interpreter', 'none');
end
