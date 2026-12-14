function fig = plotGazeboRun(runDir, waitClose)
%PLOTGAZEBORUN Gazebo'daki suru testinin (suru_test.sh) sonuc grafigi ve ozeti.
%
%   formation.plotGazeboRun()                 % en son kayit (~/ros2_swarm_drones_ws/suru_kayit)
%   formation.plotGazeboRun(runDir)
%   formation.plotGazeboRun(runDir, true)     % pencere kapanana kadar bekle (matlab -batch icin)
%
%   Okur: test.json (ayarlar, asama zamanlari), durum.csv (her drone'un 50 Hz durumu).
%   Formasyon hatasi simulate.m ile ayni tanim: takipcinin, liderin konumu + liderin
%   yonune gore dondurulmus slot ofseti noktasina uzakligi. Slotlar formation_agent'taki
%   gibi: liderin slotu orijinde, takipciler numara sirasiyla kalan slotlara.
%   Grafik kayit klasorune sonuc.png olarak da kaydedilir.

if nargin < 1 || isempty(runDir)
    base = fullfile(getenv('HOME'), 'ros2_swarm_drones_ws', 'suru_kayit');
    d = dir(base);  d = d([d.isdir] & ~startsWith({d.name}, '.'));
    assert(~isempty(d), 'formation:noRun', 'Kayit yok: %s', base);
    [~, k] = max([d.datenum]);  runDir = fullfile(base, d(k).name);
end
if nargin < 2, waitClose = false; end
runDir = char(runDir);
if startsWith(runDir, '~'), runDir = [getenv('HOME') runDir(2:end)]; end

meta = jsondecode(fileread(fullfile(runDir, 'test.json')));
A = meta.ayarlar;  N = A.n;  Ld = A.leader;  fol = setdiff(1:N, Ld);
S = readmatrix(fullfile(runDir, 'durum.csv'), 'NumHeaderLines', 1);
% sutunlar: 1 t, 2 id, 3 mode, 4 armed, 5 offboard, 6-8 p, 9-11 v, 12-14 xi, 15 psi, 16 dpsi, 17-19 alpha
R = cell(1, N);
for i = 1:N
    r = S(S(:, 2) == i, :);
    [~, u] = unique(r(:, 1));
    R{i} = r(u, :);
end

% ---- asama zamanlari (sim zamani) ve zaman ekseni: takeoff komutu = 0
as = meta.asamalar;
tTk = field(as, 'kalkis', R{Ld}(1, 1));
tFm = field(as, 'formasyon', NaN);
tGo = field(as, 'rota', NaN);
tHm = field(as, 'eve_donus', NaN);
tLd = field(as, 'inis', field(as, 'acil_inis', NaN));
tEnd = field(as, 'bitis', R{Ld}(end, 1));
tDone = NaN;
if isfield(meta, 'rota'), tDone = field(meta.rota, 'done', NaN); end

tk = R{Ld}(:, 1)';
tk = tk(tk >= tTk - 1 & tk <= tEnd);
K = numel(tk);  t = tk - tTk;
P = nan(3, N, K);  V = nan(3, N, K);
for i = 1:N
    P(:, i, :) = reshape(interp1(R{i}(:, 1), R{i}(:, 6:8), tk)', 3, 1, K);
    V(:, i, :) = reshape(interp1(R{i}(:, 1), R{i}(:, 9:11), tk)', 3, 1, K);
end
psiL = interp1(R{Ld}(:, 1), unwrap(R{Ld}(:, 15)), tk);

% ---- slotlar (formation_agent::updateOffset ile ayni) ve formasyon hatasi
Dn = formation.shapeOffsets(A.shape, N, A.spacing);
[~, ls] = min(vecnorm(Dn));
Dn = Dn - Dn(:, ls);
slot = zeros(1, N);  slot(Ld) = ls;  slot(fol) = setdiff(1:N, ls);
c = cos(psiL);  s = sin(psiL);
PL = squeeze(P(:, Ld, :));
err = nan(N, K);
for i = fol
    d = Dn(:, slot(i));
    tgt = PL + [c * d(1) - s * d(2); s * d(1) + c * d(2); d(3) * ones(1, K)];
    err(i, :) = vecnorm(squeeze(P(:, i, :)) - tgt);
end
if ~isnan(tFm), err(:, tk < tFm) = NaN; end              % formation komutundan once anlamsiz

% ---- liderin rotasi ve rotadan sapmasi
W = reshape(A.route, 2, []);
start = W(:, 1);
if isfield(meta, 'rota') && isfield(meta.rota, 'start') && ~isempty(meta.rota.start)
    start = meta.rota.start(:);
end
Wd = W - W(:, 1) + start;
try
    routeP = formation.waypointPath(Wd, A.corner_radius);
catch
    routeP = [Wd; zeros(1, size(Wd, 2))];
end
dev = nan(1, K);
if ~isnan(tGo)
    t1 = tDone;  if isnan(t1), t1 = tEnd; end
    inR = tk >= tGo & tk <= t1;
    dev(inR) = distToPolyline(PL(1:2, inR), routeP(1:2, :));
end

% ---- en yakin iki drone ve hizlar
dmin = inf(1, K);
for i = 1:N - 1
    for j = i + 1:N
        dmin = min(dmin, vecnorm(squeeze(P(:, i, :) - P(:, j, :))));
    end
end
spd = squeeze(vecnorm(V, 2, 1));                         % N x K

% ---- ozet (rota boyunca: go .. route_done)
inRoute = ~isnan(dev);
inForm = ~isnan(tFm) & tk >= tFm & (isnan(tGo) | tk < tGo);
fprintf('\n=== Suru testi: %s ===\n', runDir);
fprintf('sonuc: %s | %d drone, %s, aralik %g m, lider %g m/s, irtifa %g m\n', ...
        meta.sonuc, N, A.shape, A.spacing, A.speed, A.altitude);
summary = '';
if any(inRoute)
    for i = fol
        fprintf('  uav_%d: rota boyunca slotuna uzaklik ort %.2f m, maks %.2f m\n', ...
                i, mean(err(i, inRoute), 'omitnan'), max(err(i, inRoute)));
    end
    eAll = err(fol, inRoute);
    fprintf('  lider: rotadan sapma ort %.2f m, maks %.2f m\n', mean(dev(inRoute)), max(dev(inRoute)));
    fprintf('  en kucuk drone arasi mesafe: rotada %.2f m', min(dmin(inRoute)));
    summary = sprintf(['rota boyunca takipci hatasi ort %.2f / maks %.2f m | liderin rotadan sapmasi ', ...
                       'maks %.2f m | en kucuk mesafe %.2f m'], mean(eAll(:), 'omitnan'), max(eAll(:)), ...
                      max(dev(inRoute)), min(dmin(inRoute)));
    if any(inForm), fprintf(', formasyona girerken %.2f m', min(dmin(inForm))); end
    fprintf(' (Ds %.1f m)\n', A.ds);
    if ~isnan(tDone)
        fprintf('  rota suresi %.1f s (planlanan %.1f s)\n', tDone - tGo, field(meta.rota, 'duration', NaN));
    end
end

% ---- grafik
col = lines(N);  col(Ld, :) = [0 0 0];                   % lider siyah
quiet = [0.5 0.5 0.5];  cL = [0 0.45 0.85];
g = formation.buildGraph(N, A.graph, Ld);
fig = figure('Name', ['Suru testi ' meta.tarih], 'NumberTitle', 'off', 'Position', [60 60 1600 950], 'Color', 'w');
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% ustten gorunum
ax = nexttile(tl, [1 2]);  hold(ax, 'on');  grid(ax, 'on');  axis(ax, 'equal');
plot(ax, routeP(1, :), routeP(2, :), '--', 'Color', quiet, 'LineWidth', 1);
plot(ax, Wd(1, :), Wd(2, :), 'x', 'Color', quiet, 'MarkerSize', 10, 'LineWidth', 1.5);
for i = 1:N
    plot(ax, squeeze(P(1, i, :)), squeeze(P(2, i, :)), '-', 'Color', [col(i, :) 0.55], 'LineWidth', 1.2 + 1.3 * (i == Ld));
end
if any(inRoute)
    kr = find(inRoute);
    ks = round(linspace(kr(1), kr(end), 7));
    for k = ks
        Pk = P(:, :, k);
        for e = 1:size(g.edges, 1)
            ij = g.edges(e, :);
            if any(ij == Ld)
                plot(ax, Pk(1, ij), Pk(2, ij), '--', 'Color', cL, 'LineWidth', 1);
            else
                plot(ax, Pk(1, ij), Pk(2, ij), ':', 'Color', quiet, 'LineWidth', 0.8);
            end
        end
        scatter(ax, Pk(1, fol), Pk(2, fol), 36, col(fol, :), 'filled', 'MarkerEdgeColor', 'k');
        plot(ax, Pk(1, Ld), Pk(2, Ld), 'p', 'MarkerFaceColor', 'y', 'MarkerEdgeColor', 'k', 'MarkerSize', 15);
        text(ax, Pk(1, Ld) + 1.5, Pk(2, Ld) + 2.5, sprintf('%.0f s', t(k)), 'FontSize', 9, 'Color', quiet);
    end
end
for i = 1:N
    plot(ax, P(1, i, 1), P(2, i, 1), 'o', 'Color', col(i, :), 'MarkerSize', 8, 'LineWidth', 1.5);
    plot(ax, P(1, i, end), P(2, i, end), 'v', 'Color', col(i, :), 'MarkerFaceColor', col(i, :), 'MarkerSize', 7);
end
lg = arrayfun(@(i) sprintf('uav\\_%d%s', i, ternary(i == Ld, ' (lider, gimballi)', '')), 1:N, 'UniformOutput', false);
hl = gobjects(1, N);
for i = 1:N, hl(i) = plot(ax, NaN, NaN, '-', 'Color', col(i, :), 'LineWidth', 1.5 + (i == Ld)); end
legend(ax, hl, lg, 'Location', 'best');
xlabel(ax, 'x (dogu) [m]');  ylabel(ax, 'y (kuzey) [m]');
title(ax, {'Ustten: izler (o kalkis, v inis: kalkis noktasina doner), rota boyunca formasyon anlari (yildiz: lider) | gri kesikli = rota', ...
           'mavi kesikli = liderin konumunu goren baglanti, noktali = diger komsuluk (takipci lidere yakin komsusunu dinler)'}, ...
      'FontWeight', 'normal');

% irtifa
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = 1:N
    plot(ax, t, squeeze(P(3, i, :)), 'Color', col(i, :), 'LineWidth', 1 + (i == Ld));
end
yline(ax, A.altitude, ':', sprintf('%g m', A.altitude), 'Color', quiet);
markPhases(ax, tTk, tFm, tGo, tDone, tHm, tLd);
xlim(ax, [t(1) t(end)]);
xlabel(ax, 'zaman (takeoff = 0) [s]');  ylabel(ax, 'z [m]');
title(ax, 'Irtifa', 'FontWeight', 'normal');

% formasyon hatasi + liderin rotadan sapmasi
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = fol
    plot(ax, t, floorLog(err(i, :)), 'Color', col(i, :), 'LineWidth', 1.2);
end
plot(ax, t, floorLog(dev), 'k--', 'LineWidth', 1);
markPhases(ax, tTk, tFm, tGo, tDone, tHm, tLd);
set(ax, 'YScale', 'log');  xlim(ax, [t(1) t(end)]);
xlabel(ax, 'zaman [s]');  ylabel(ax, 'hata [m]');
title(ax, 'Takipcilerin slotlarina uzakligi (kesikli: liderin rotadan sapmasi)', 'FontWeight', 'normal');

% en yakin iki drone
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, t, dmin, 'k', 'LineWidth', 1.3);
yline(ax, A.ds, 'r--', sprintf('Ds = %.1f m', A.ds), 'LineWidth', 1.2);
markPhases(ax, tTk, tFm, tGo, tDone, tHm, tLd);
xlim(ax, [t(1) t(end)]);  ylim(ax, [0 max(dmin(isfinite(dmin))) * 1.1]);
xlabel(ax, 'zaman [s]');  ylabel(ax, 'en yakin iki drone [m]');
title(ax, 'Drone''lar arasi en kucuk mesafe (yerde 2 m aralikla dogarlar)', 'FontWeight', 'normal');

% hizlar
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = 1:N
    plot(ax, t, spd(i, :), 'Color', col(i, :), 'LineWidth', 1 + 1.2 * (i == Ld));
end
yline(ax, A.speed, ':', sprintf('lider %g m/s', A.speed), 'Color', quiet);
yline(ax, 5, 'r--', 'v_{max} 5 m/s');
markPhases(ax, tTk, tFm, tGo, tDone, tHm, tLd);
xlim(ax, [t(1) t(end)]);  ylim(ax, [0 5.6]);
xlabel(ax, 'zaman [s]');  ylabel(ax, 'hiz [m/s]');
title(ax, 'Hizlar (siyah: lider)', 'FontWeight', 'normal');

title(tl, {sprintf('Gazebo suru testi (%s): %d drone, %s, aralik %g m, lider %g m/s, %g m irtifa | sonuc: %s', ...
                   meta.tarih, N, A.shape, A.spacing, A.speed, A.altitude, meta.sonuc), summary}, ...
      'FontWeight', 'bold', 'FontSize', 11);
drawnow;
exportgraphics(fig, fullfile(runDir, 'sonuc.png'), 'Resolution', 110);
fprintf('grafik: %s\n', fullfile(runDir, 'sonuc.png'));
if waitClose
    waitfor(fig);
end
end

function markPhases(ax, tTk, tFm, tGo, tDone, tHm, tLd)
% asama komutlari: formation, go, route_done, home, land (zaman takeoff'a gore)
names = {'formation', 'go', 'rota bitti', 'home', 'land'};
ts = [tFm, tGo, tDone, tHm, tLd] - tTk;
for k = find(~isnan(ts))
    xline(ax, ts(k), '-', names{k}, 'Color', [0.6 0 0.6], 'FontSize', 8, 'LabelVerticalAlignment', 'bottom');
end
end

function y = floorLog(y)
% log eksende 0'a yakin degerler 1 mm'de gorunsun; NaN (o asamada anlamsiz) bos kalsin
y(y < 1e-3) = 1e-3;
end

function d = distToPolyline(X, Q)
% X: 2xK noktalar, Q: 2xM polyline -> her noktanin polyline'a en kisa uzakligi
d = inf(1, size(X, 2));
for m = 1:size(Q, 2) - 1
    a = Q(:, m);  ab = Q(:, m + 1) - a;  L2 = ab' * ab;
    if L2 < 1e-12, continue; end
    u = max(0, min(1, (ab' * (X - a)) / L2));
    d = min(d, vecnorm(X - (a + ab .* u)));
end
end

function v = field(s, name, default)
if isstruct(s) && isfield(s, name) && ~isempty(s.(name)) && isnumeric(s.(name))
    v = s.(name);
else
    v = default;
end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
