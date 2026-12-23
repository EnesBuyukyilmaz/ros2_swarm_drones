function fig = plotNavPlanXYZ(plan, varargin)
%PLOTNAVPLANXYZ Nav2 yolunu map frame'inin x, y, z eksenlerinde cizer.
%
%   viz.plotNavPlanXYZ(plan)
%   viz.plotNavPlanXYZ(plan, 'AxisLength', 30)   % map frame oklarinin boyu [m]
%
%   Sol: 3B gorunum, orijinde map frame'i (x dogu kirmizi, y kuzey yesil,
%        z yukari mavi). Sag: x(s), y(s), z(s); s = yol boyunca yay uzunlugu.
%   plan : ugv.loadNavPlan ciktisi

opt = inputParser;
opt.addParameter('AxisLength', 50);
opt.parse(varargin{:});
L = opt.Results.AxisLength;

P = plan.P;
s = [0, cumsum(vecnorm(diff(P, 1, 2)))];

fig = figure('Name', 'Nav2 plan (map frame)', 'Position', [60 60 1500 650], 'Color', 'w');
tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact');

% ---- 3B: map frame + yol ------------------------------------------------
ax = nexttile(tl, 1, [3 1]); hold(ax, 'on'); grid(ax, 'on');
quiver3(ax, 0, 0, 0, L, 0, 0, 0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.4);
quiver3(ax, 0, 0, 0, 0, L, 0, 0, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.4);
quiver3(ax, 0, 0, 0, 0, 0, L, 0, 'b', 'LineWidth', 2, 'MaxHeadSize', 0.4);
text(ax, L * 1.08, 0, 0, 'x_{map}', 'Color', 'r');
text(ax, 0, L * 1.08, 0, 'y_{map}', 'Color', 'g');
text(ax, 0, 0, L * 1.08, 'z_{map}', 'Color', 'b');
text(ax, 0, 0, -L * 0.12, 'map (0,0,0)');

hp = plot3(ax, P(1, :), P(2, :), P(3, :), '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 2);
hs = plot3(ax, P(1, 1), P(2, 1), P(3, 1), 'o', 'MarkerSize', 9, ...
           'MarkerFaceColor', [0.47 0.67 0.19], 'MarkerEdgeColor', [0.47 0.67 0.19]);
hg = plot3(ax, P(1, end), P(2, end), P(3, end), 'p', 'MarkerSize', 14, ...
           'MarkerFaceColor', [0.64 0.08 0.18], 'MarkerEdgeColor', [0.64 0.08 0.18]);
axis(ax, 'equal'); view(ax, -35, 30);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
legend(ax, [hp hs hg], {'Nav2 yolu', 'baslangic (robot)', 'hedef'}, 'Location', 'northeast');
title(ax, sprintf('frame = %s,  %d poz,  %.1f m', plan.frameId, size(P, 2), plan.length), ...
      'Interpreter', 'none');

% ---- x(s), y(s), z(s) ---------------------------------------------------
names = {'x [m]', 'y [m]', 'z [m]'};
cols  = {'r', 'g', 'b'};
for k = 1:3
    a = nexttile(tl, 2 * k);
    plot(a, s, P(k, :), cols{k}, 'LineWidth', 1.5); grid(a, 'on');
    ylabel(a, names{k});
    if k == 3
        xlabel(a, 's  [m]  (yol boyunca mesafe)');
        if all(P(3, :) == 0)
            ylim(a, [-1 1]);
            text(a, s(end) / 2, 0.5, 'z = 0 (NavFn 2B planlar)', 'HorizontalAlignment', 'center');
        end
    end
end
end
