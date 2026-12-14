function fig = plotRun(rows, pathP, cfg, pngFile, marks)
%PLOTRUN Bir inis kosusunun ozet grafigi (landing.runServer cagirir).
%
%   fig = landing.plotRun(rows, pathP, cfg, pngFile, marks)
%
%   rows    landing.Recorder satirlari (kosunun basindan itibaren)
%   pathP   3 x K UGV yolu, drone yerel ENU (bos olabilir)
%   pngFile bos degilse grafik buraya da kaydedilir
%   marks   son yaklasma: struct t (sim), rendezvous (3x1), ugvStop (2x1); bos olabilir
%
%   Frame: drone'un yerel ENU'su (PX4 EKF orijini). UGV rotasi = UGV'nin kendi
%   odometrisi (EKF + GPS); pad = AprilTag olcumu (tag gorundugunde);
%   hedef = plan anina kaydirilmis pad + cfg.landing.targetHeight. Gazebo
%   gercek pozu kullanilmaz: hatalar drone'un kendi tahminine gore.

if nargin < 5, marks = []; end
h = cfg.landing.targetHeight;
hasD = arrayfun(@(r) ~isempty(r.drone) && ~isnan(r.tState), rows);
hasT = arrayfun(@(r) ~isempty(r.target), rows) & hasD;
hasP = arrayfun(@(r) ~isempty(r.pad), rows) & hasD;      % plan + son yaklasma satirlari
hasU = arrayfun(@(r) ~isempty(r.ugv), rows);
if ~any(hasT)
    error('landing:plotRun', 'kosuda cozulmus plan yok');
end
t0 = min([rows(hasD).tState]);

% drone izi (tekrarlanan damgalar atilir)
[~, iu] = unique([rows(hasD).tState]);
D = [rows(hasD).drone];  D = D(:, iu);
U = [rows(hasU).ugv];                                       % UGV rotasi (2 x n)

% plan dongusu satirlari: gecikme / red istatistigi
R  = rows(hasT);
acc  = [R.accepted];
late = strcmp({R.why}, 'gec');
rej  = ~acc & ~late;
solve = [R.solveMs];
tT = [R.tState] - t0;

% hata ve yukseklik: plan satirinda hedefin pad'i (plan anina kaydirilmis),
% son yaklasmada tag'den olculen pad
Q  = rows(hasP);
tQ = [Q.tState] - t0;
Dq = [Q.drone];  Pq = [Q.pad];
ref = Pq;
isPlan = arrayfun(@(r) ~isempty(r.target), Q);
if any(isPlan)
    Tg = [Q(isPlan).target];
    ref(:, isPlan) = Tg - [0; 0; h];
end
eh = vecnorm(Dq(1:2, :) - ref(1:2, :));
hz = Dq(3, :) - ref(3, :);
iCatch = find(eh < 0.3 & hz < 1.0, 1);
tFinal = NaN;
if ~isempty(marks), tFinal = marks.t - t0; end
zg = median(Pq(3, :)) - cfg.est.padOffset(3);              % zemin tahmini

cU = [0 0.45 0.85];  cD = [0.85 0.2 0.1];  cP = [0.3 0.75 0.95];
fig = figure('Name', ['Inis ' char(datetime('now', 'Format', 'HH:mm:ss'))], 'NumberTitle', 'off', ...
             'Position', [80 80 1500 900], 'Color', 'w');
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% ---- ustten ----
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  axis(ax, 'equal');
hh = gobjects(0);  lb = {};
if ~isempty(pathP)
    hh(end+1) = plot(ax, pathP(1, :), pathP(2, :), ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.2);
    lb{end+1} = 'UGV yolu (Nav2)';
end
if ~isempty(U)
    hh(end+1) = plot(ax, U(1, :), U(2, :), '-', 'Color', cU, 'LineWidth', 2.5);  lb{end+1} = 'UGV rotası (odometri)';
end
hh(end+1) = plot(ax, Pq(1, :), Pq(2, :), '.', 'Color', cP, 'MarkerSize', 7);   lb{end+1} = 'pad (tag ölçümü)';
hh(end+1) = plot(ax, D(1, :), D(2, :), '-', 'Color', cD, 'LineWidth', 1.5);    lb{end+1} = 'drone rotası';
plot(ax, D(1, 1), D(2, 1), 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 9, 'HandleVisibility', 'off');
text(ax, D(1, 1), D(2, 1), '  başlangıç', 'FontSize', 9);
plot(ax, D(1, end), D(2, end), 'kx', 'MarkerSize', 12, 'LineWidth', 2, 'HandleVisibility', 'off');
if ~isempty(iCatch)
    plot(ax, Dq(1, iCatch), Dq(2, iCatch), 'kd', 'MarkerFaceColor', 'g', 'MarkerSize', 9, 'HandleVisibility', 'off');
    text(ax, Dq(1, iCatch), Dq(2, iCatch), sprintf('  yakalandı (%.1f s)', tQ(iCatch)), 'FontSize', 9);
end
if ~isempty(marks)
    hh(end+1) = plot(ax, marks.rendezvous(1), marks.rendezvous(2), 'kp', 'MarkerFaceColor', 'm', 'MarkerSize', 14);
    lb{end+1} = 'buluşma noktası';
    hh(end+1) = plot(ax, marks.ugvStop(1), marks.ugvStop(2), 'ks', 'MarkerFaceColor', cU, 'MarkerSize', 9);
    lb{end+1} = 'UGV durma noktası';
end
xlabel(ax, 'x (doğu) [m]');  ylabel(ax, 'y (kuzey) [m]');
legend(ax, hh, lb, 'Location', 'best');
title(ax, 'Üstten görünüm (drone yerel ENU)');

% ---- 3B ----
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
if ~isempty(pathP)
    plot3(ax, pathP(1, :), pathP(2, :), zg * ones(1, size(pathP, 2)), ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.2);
end
if ~isempty(U)
    plot3(ax, U(1, :), U(2, :), zg * ones(1, size(U, 2)), '-', 'Color', cU, 'LineWidth', 2.5);
end
plot3(ax, Pq(1, :), Pq(2, :), Pq(3, :), '.', 'Color', cP, 'MarkerSize', 7);
plot3(ax, D(1, :), D(2, :), D(3, :), '-', 'Color', cD, 'LineWidth', 1.5);
plot3(ax, D(1, 1), D(2, 1), D(3, 1), 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 9);
plot3(ax, D(1, end), D(2, end), D(3, end), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
if ~isempty(marks)
    plot3(ax, marks.rendezvous(1), marks.rendezvous(2), marks.rendezvous(3), 'kp', 'MarkerFaceColor', 'm', 'MarkerSize', 14);
end
axis(ax, 'equal');  view(ax, -35, 25);
xlabel(ax, 'x [m]');  ylabel(ax, 'y [m]');  zlabel(ax, 'z [m]');
title(ax, '3B rotalar (UGV zeminde)');

% ---- yatay hata ----
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, tQ, max(eh, 1e-3), '-', 'Color', cD, 'LineWidth', 1.5);
ehT = eh(isPlan);                                           % plan satirlari, R ile ayni sira
if any(late), plot(ax, tT(late), max(ehT(late), 1e-3), 'kx', 'MarkerSize', 8); end
if any(rej),  plot(ax, tT(rej), max(ehT(rej), 1e-3), 'ko', 'MarkerSize', 6); end
yline(ax, 0.3, '--', '0.3 m', 'Color', [0.3 0.3 0.3]);
if ~isnan(tFinal), xline(ax, tFinal, '-', 'son yaklaşma', 'Color', [0.6 0 0.6]); end
set(ax, 'YScale', 'log');  xlim(ax, [0 max(tQ(end), 1)]);
xlabel(ax, 'inişten beri süre [s]');  ylabel(ax, 'drone - pad yatay [m]');
title(ax, 'Yatay hata (x: geç kalan plan, o: reddedilen)');

% ---- pad ustu yukseklik ----
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, tQ, hz, '-', 'Color', cD, 'LineWidth', 1.5);
yline(ax, h, '--', sprintf('hedef pad + %.1f m', h), 'Color', [0 0.5 0]);
yline(ax, 0, '-', 'pad', 'Color', cU);
if ~isnan(tFinal), xline(ax, tFinal, '-', 'son yaklaşma', 'Color', [0.6 0 0.6]); end
xlim(ax, [0 max(tQ(end), 1)]);  ylim(ax, [min(-0.2, min(hz)) max(hz) * 1.05 + 0.1]);
xlabel(ax, 'inişten beri süre [s]');  ylabel(ax, 'drone - pad yükseklik [m]');
title(ax, 'Pad üstü yükseklik');

fin = '';
if ~isnan(tFinal), fin = sprintf(' | son yaklaşma %.1f s''de', tFinal); end
title(tl, sprintf(['İniş özeti: %.1f s | plan %d gönderildi, %d geç, %d reddedildi | ', ...
    'çözüm ort %.0f ms, maks %.0f ms%s | son ölçüm: yatay %.2f m, pad üstü %.2f m'], ...
    max([rows(hasD).tState]) - t0, nnz(acc), nnz(late), nnz(rej), mean(solve), max(solve), ...
    fin, eh(end), hz(end)), 'FontWeight', 'bold');
drawnow;
if nargin >= 4 && ~isempty(pngFile)
    exportgraphics(fig, pngFile, 'Resolution', 110);
end
end
