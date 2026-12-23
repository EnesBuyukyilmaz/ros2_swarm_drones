function fig = plotResults(log, pngFile)
%PLOTRESULTS Lider-takipci formasyon simulasyonunun ozet grafigi.
%
%   fig = formation.plotResults(log, 'formation_sim.png')

F = log.cfg;  N = F.N;  g = log.graph;  an = log.an;  Ld = log.leader;  fol = g.followers;
t = log.t;  P = log.P;
col = lines(N);  col(Ld, :) = [0 0 0];                  % lider siyah
quiet = [0.5 0.5 0.5];  cL = [0 0.45 0.85];
snaps = unique([0, 12, 24, F.switchTime, F.switchTime + 10, 58, t(end)]);
snaps = snaps(snaps <= t(end));
ks = arrayfun(@(s) find(t >= s, 1), snaps);

fig = figure('Name', 'Formasyon simulasyonu', 'NumberTitle', 'off', 'Position', [60 60 1600 950], 'Color', 'w');
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% ---- ustten gorunum
ax = nexttile(tl, [1 2]);  hold(ax, 'on');  grid(ax, 'on');  axis(ax, 'equal');
plot(ax, log.routeP(1, :), log.routeP(2, :), '--', 'Color', quiet, 'LineWidth', 1);
plot(ax, F.waypoints(1, :), F.waypoints(2, :), 'x', 'Color', quiet, 'MarkerSize', 10, 'LineWidth', 1.5);
for i = 1:N
    lw = 1.2 + 1.3 * (i == Ld);
    plot(ax, squeeze(P(1, i, :)), squeeze(P(2, i, :)), '-', 'Color', [col(i, :) 0.55], 'LineWidth', lw);
end
for m = 1:numel(ks)
    k = ks(m);  Pk = P(:, :, k);
    for e = 1:size(g.edges, 1)
        ij = g.edges(e, :);
        if any(ij == Ld)                                 % liderin komsulari: liderin konumunu gorur
            plot(ax, Pk(1, ij), Pk(2, ij), '--', 'Color', cL, 'LineWidth', 1);
        else
            plot(ax, Pk(1, ij), Pk(2, ij), ':', 'Color', quiet, 'LineWidth', 0.8);
        end
    end
    scatter(ax, Pk(1, fol), Pk(2, fol), 36, col(fol, :), 'filled', 'MarkerEdgeColor', 'k');
    plot(ax, Pk(1, Ld), Pk(2, Ld), 'p', 'MarkerFaceColor', 'y', 'MarkerEdgeColor', 'k', 'MarkerSize', 15);
    text(ax, Pk(1, Ld) + 1.5, Pk(2, Ld) + 2.5, sprintf('%.0f s', t(k)), 'FontSize', 9, 'Color', quiet);
end
xlabel(ax, 'x (dogu) [m]');  ylabel(ax, 'y (kuzey) [m]');
title(ax, {sprintf('Ustten: lider (yildiz, siyah iz) ve %d takipci | gri kesikli = rota', N - 1), ...
           'mavi kesikli = liderin konumunu goren baglanti, noktali = diger komsuluk | takipci lidere yakin komsusunu dinler'}, ...
      'FontWeight', 'normal');

% ---- 3B
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot3(ax, log.routeP(1, :), log.routeP(2, :), F.altitude * ones(1, size(log.routeP, 2)), '--', 'Color', quiet);
for i = 1:N
    plot3(ax, squeeze(P(1, i, :)), squeeze(P(2, i, :)), squeeze(P(3, i, :)), '-', 'Color', col(i, :), ...
          'LineWidth', 1.2 + 1.3 * (i == Ld));
end
xy = reshape(P(1:2, :, :), 2, []);
xlim(ax, [min(xy(1, :)) - 5, max(xy(1, :)) + 5]);  ylim(ax, [min(xy(2, :)) - 5, max(xy(2, :)) + 5]);
zlim(ax, [0 F.altitude + 4]);  daspect(ax, [1 1 0.4]);  view(ax, -40, 30);
xlabel(ax, 'x [m]');  ylabel(ax, 'y [m]');  zlabel(ax, 'z [m]');
title(ax, '3B', 'FontWeight', 'normal');

% ---- formasyon hatasi
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = fol
    plot(ax, t, max(log.err(i, :), 1e-3), 'Color', col(i, :), 'LineWidth', 1.2);
end
plot(ax, t, max(log.err(Ld, :), 1e-3), 'k--', 'LineWidth', 1);
markSwitch(ax, log);
set(ax, 'YScale', 'log');  xlim(ax, [0 t(end)]);
xlabel(ax, 'zaman [s]');  ylabel(ax, 'hata [m]');
title(ax, sprintf('Takipcilerin slotlarina uzakligi (kesikli: liderin rotadan sapmasi) | analiz ~%.1f s', ...
      max(an.settle)), 'FontWeight', 'normal');

% ---- en yakin iki drone
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
act = log.nActive > 0;
yl = [0 max(log.minDist) * 1.1];
d = diff([false act false]);  a0 = find(d == 1);  a1 = find(d == -1) - 1;
for m = 1:numel(a0)
    patch(ax, t([a0(m) a1(m) a1(m) a0(m)]), yl([1 1 2 2]), [1 0.85 0.6], 'EdgeColor', 'none', 'FaceAlpha', 0.6);
end
plot(ax, t, log.minDist, 'k', 'LineWidth', 1.3);
yline(ax, F.Ds, 'r--', sprintf('Ds = %.1f m', F.Ds), 'LineWidth', 1.2);
markSwitch(ax, log);
xlim(ax, [0 t(end)]);  ylim(ax, yl);
xlabel(ax, 'zaman [s]');  ylabel(ax, 'en yakin iki drone [m]');
title(ax, 'Drone''lar arasi en kucuk mesafe (turuncu: CBF devrede)', 'FontWeight', 'normal');

% ---- hizlar
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = 1:N
    plot(ax, t, vecnorm(squeeze(log.V(:, i, :))), 'Color', col(i, :), 'LineWidth', 1 + 1.2 * (i == Ld));
end
yline(ax, 5, 'r--', 'v_{max} 5 m/s');
markSwitch(ax, log);
xlim(ax, [0 t(end)]);  ylim(ax, [0 5.6]);
xlabel(ax, 'zaman [s]');  ylabel(ax, 'hiz [m/s]');
title(ax, 'Hizlar (siyah: lider)', 'FontWeight', 'normal');

title(tl, sprintf(['%d drone, %s graf, lider drone %d, liderin konumunu goren: %s | N = D^{-1}M ozdegerleri %s | ', ...
    'ayrik zaman: %s | en kucuk mesafe %.2f m (Ds %.1f) | son hata maks %.2f m'], ...
    N, g.type, Ld, mat2str(an.leaderNbrs), mat2str(an.mu, 2), ternary(an.stable, 'kararli', 'KARARSIZ'), ...
    min(log.minDist), F.Ds, max(log.err(fol, end))), 'FontWeight', 'bold', 'FontSize', 11);
if ~F.reassign
    subtitle(tl, 'Gecis yeniden atama OLMADAN (takipciler sirasini korur): yollar kesisir, carpismayi CBF onler');
end
drawnow;
if nargin >= 2 && ~isempty(pngFile)
    exportgraphics(fig, pngFile, 'Resolution', 110);
end
end

function markSwitch(ax, log)
if ~isnan(log.tSwitch)
    xline(ax, log.tSwitch, '-', sprintf('%s -> %s', log.shapes{1}, log.shapes{2}), 'Color', [0.6 0 0.6]);
end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
