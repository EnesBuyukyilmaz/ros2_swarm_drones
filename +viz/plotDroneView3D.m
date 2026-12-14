function fig = plotDroneView3D(loc, varargin)
%PLOTDRONEVIEW3D est.locateUgv sonucunu 3B cizer (drone'un yerel ENU frame'i).
%
%   viz.plotDroneView3D(loc)
%   viz.plotDroneView3D(loc, 'Ahead', 60, 'CloseUp', 5, 'View', [-35 25])
%
%   Sol : genel gorunum; orijinde PX4 yerel ENU frame'i (x dogu, y kuzey,
%         z yukari), UGV'nin onundeki yol.
%   Sag : drone - UGV bolgesine yakin plan. Kesikli sari cizgi AprilTag
%         olcumu (drone -> pad gorus vektoru), noktali mavi cizgi drone'un
%         yere izdusumu.

opt = inputParser;
opt.addParameter('Ahead', 60);          % UGV'nin onunde gosterilecek yol [m]
opt.addParameter('CloseUp', 5);         % yakin planin yatay yari genisligi [m]
opt.addParameter('AxisLength', 5);      % frame oklarinin boyu [m]
opt.addParameter('View', [-35 25]);
opt.parse(varargin{:});

fig = figure('Name', 'Drone view 3D', 'Position', [60 60 1600 750], 'Color', 'w');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');

% ---- genel gorunum ------------------------------------------------------------
ax1 = nexttile(tl);
drawScene(ax1, loc, opt.Results.Ahead, true, opt.Results.AxisLength);
axis(ax1, 'equal'); view(ax1, opt.Results.View);
title(ax1, sprintf('genel: UGV s_0 = %.1f m, kalan %.1f m', loc.s0, loc.remaining));

% ---- yakin plan -----------------------------------------------------------------
ax2 = nexttile(tl);
[h, names] = drawScene(ax2, loc, opt.Results.Ahead, false, opt.Results.AxisLength);
c = (loc.drone.p(1:2) + loc.ugv.p) / 2;
w = opt.Results.CloseUp;
xlim(ax2, c(1) + [-w w]); ylim(ax2, c(2) + [-w w]);
zlim(ax2, [-0.5, loc.drone.p(3) + 1.5]);
daspect(ax2, [1 1 1]); view(ax2, opt.Results.View);
title(ax2, sprintf('yakin plan: UGV %.1f m/s (%s)', loc.speed, loc.controller), 'Interpreter', 'none');
lg = legend(ax2, h, names);
lg.Layout.Tile = 'east';
end

function [h, names] = drawScene(ax, loc, aheadLen, showFrame, L)
cPath = [0.85 0.33 0.10];  cDrone = [0.00 0.45 0.74];
cUgv  = [0.47 0.67 0.19];  cGps   = [0.50 0.50 0.50];  cTag = [0.93 0.69 0.13];

hold(ax, 'on'); grid(ax, 'on');
h = gobjects(0); names = {};
P = loc.path.P;  s = loc.path.s;
ahead  = s >= loc.s0 & s <= loc.s0 + aheadLen;
behind = s <= loc.s0 & s >= loc.s0 - aheadLen;
near   = ahead | behind;
dp = loc.drone.p;
up = [loc.ugv.p; 0];

if showFrame                                    % PX4 yerel ENU orijini
    quiver3(ax, 0, 0, 0, L, 0, 0, 0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(ax, 0, 0, 0, 0, L, 0, 0, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(ax, 0, 0, 0, 0, 0, L, 0, 'b', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    text(ax, L*1.15, 0, 0, 'x', 'Color', 'r', 'FontWeight', 'bold');
    text(ax, 0, L*1.15, 0, 'y', 'Color', 'g', 'FontWeight', 'bold');
    text(ax, 0, 0, L*1.15, 'z', 'Color', 'b', 'FontWeight', 'bold');
end

h(end+1) = plot3(ax, loc.path.Pgps(1, near), loc.path.Pgps(2, near), loc.path.Pgps(3, near), ...
                 '--', 'Color', cGps, 'LineWidth', 1);
names{end+1} = 'yol (sadece GPS)';
plot3(ax, P(1, behind), P(2, behind), P(3, behind), '-', 'Color', [cPath 0.35], 'LineWidth', 1.5);
h(end+1) = plot3(ax, P(1, ahead), P(2, ahead), P(3, ahead), '-', 'Color', cPath, 'LineWidth', 3);
names{end+1} = 'yol (AprilTag''e sabit), kalan kisim';

h(end+1) = plot3(ax, dp(1), dp(2), dp(3), '^', 'MarkerSize', 12, 'MarkerFaceColor', cDrone, 'MarkerEdgeColor', 'k');
names{end+1} = sprintf('drone, z = %.2f m (ok: heading)', dp(3));
quiver3(ax, dp(1), dp(2), dp(3), 2*cos(loc.drone.yaw), 2*sin(loc.drone.yaw), 0, 0, ...
        'Color', cDrone, 'LineWidth', 2.5, 'MaxHeadSize', 0.6);
plot3(ax, [dp(1) dp(1)], [dp(2) dp(2)], [dp(3) 0], ':', 'Color', cDrone, 'LineWidth', 1.2);

if loc.tagVisible
    pd = loc.pad;
    h(end+1) = plot3(ax, [dp(1) pd(1)], [dp(2) pd(2)], [dp(3) pd(3)], '--', 'Color', cTag, 'LineWidth', 2);
    names{end+1} = sprintf('AprilTag olcumu, %.2f m', norm(pd - dp));
    h(end+1) = plot3(ax, pd(1), pd(2), pd(3), 'p', 'MarkerSize', 15, 'MarkerFaceColor', cTag, 'MarkerEdgeColor', 'k');
    names{end+1} = sprintf('pad (AprilTag), z = %.2f m', pd(3));
end

h(end+1) = plot3(ax, up(1), up(2), up(3), 's', 'MarkerSize', 12, 'MarkerFaceColor', cUgv, 'MarkerEdgeColor', 'k');
names{end+1} = sprintf('UGV (%s) (ok: IMU yonu)', strrep(loc.ugv.source, '_', ' '));
quiver3(ax, up(1), up(2), up(3), 2*cos(loc.ugv.yaw), 2*sin(loc.ugv.yaw), 0, 0, ...
        'Color', cUgv, 'LineWidth', 2.5, 'MaxHeadSize', 0.6);
h(end+1) = plot3(ax, loc.ugvSelf.p(1), loc.ugvSelf.p(2), 0, 'o', 'MarkerSize', 10, 'LineWidth', 1.5, 'MarkerEdgeColor', cGps);
names{end+1} = 'UGV (kendi GPS/EKF)';
if ~isempty(loc.truth)
    T = [loc.truth.drone, [loc.truth.ugv; 0]];
    if isfield(loc.truth, 'pad'), T = [T, loc.truth.pad]; end
    h(end+1) = plot3(ax, T(1, :), T(2, :), T(3, :), 'kx', 'MarkerSize', 12, 'LineWidth', 2, 'LineStyle', 'none');
    names{end+1} = 'Gazebo gercek (drone, UGV, pad)';
end
xlabel(ax, 'x [m] (dogu)'); ylabel(ax, 'y [m] (kuzey)'); zlabel(ax, 'z [m] (yukari)');
end
