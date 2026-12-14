function ax = plotNavPlan(plan, map, varargin)
%PLOTNAVPLAN Nav2 yolunu yol haritasinin ustune map frame'inde cizer.
%
%   viz.plotNavPlan(plan, map)                  % tum harita
%   viz.plotNavPlan(plan, map, 'Margin', 20)    % yola yakinlastir [m]
%   viz.plotNavPlan(plan, map, 'Parent', ax)
%
%   plan : ugv.loadNavPlan ciktisi     map : viz.loadOccupancyMap ciktisi

opt = inputParser;
opt.addParameter('Parent', []);
opt.addParameter('Margin', inf);
opt.parse(varargin{:});
ax = opt.Results.Parent;
if isempty(ax), ax = gca; end

% beyaz = surulebilir, koyu gri = dolu (renk lejanta girmesin diye image)
rgb = repmat(0.25 + 0.75 * map.free, 1, 1, 3);
image(ax, map.x, map.y, rgb);
set(ax, 'YDir', 'normal');
axis(ax, 'equal'); hold(ax, 'on'); grid(ax, 'on');

P = plan.P;
plot(ax, P(1, :), P(2, :), '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 2);
plot(ax, P(1, 1), P(2, 1), 'o', 'MarkerSize', 9, 'LineWidth', 2, ...
     'MarkerEdgeColor', [0.47 0.67 0.19], 'MarkerFaceColor', [0.47 0.67 0.19]);
plot(ax, P(1, end), P(2, end), 'p', 'MarkerSize', 14, 'LineWidth', 1.5, ...
     'MarkerEdgeColor', [0.64 0.08 0.18], 'MarkerFaceColor', [0.64 0.08 0.18]);

if isfinite(opt.Results.Margin)
    m = opt.Results.Margin;
    xlim(ax, [min(P(1, :)) - m, max(P(1, :)) + m]);
    ylim(ax, [min(P(2, :)) - m, max(P(2, :)) + m]);
else
    xlim(ax, map.x([1 end])); ylim(ax, map.y([1 end]));
end

xlabel(ax, 'x [m]  (dogu)'); ylabel(ax, 'y [m]  (kuzey)');
legend(ax, {'Nav2 yolu', 'baslangic (robot)', 'hedef'}, 'Location', 'best');
title(ax, sprintf('/plan  frame=%s  %d poz, %.1f m', plan.frameId, size(P, 2), plan.length), ...
      'Interpreter', 'none');
end
