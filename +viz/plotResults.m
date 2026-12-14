function plotResults(kayit, dosyaOneki)
%PLOTRESULTS  Rapor kalitesinde final figurler (Step 7).
%
%   viz.plotResults(kayit)                % ekranda goster
%   viz.plotResults(kayit, 'fig/kosum')   % ayrica 300 dpi PNG kaydet
%
%   Figur 1: 3D sahne -- raporun ana gorseli
%   Figur 2: 2x2 analiz -- mesafe, hiz, ivme, cozum sureleri
%
%   kayit: basit_replanning.m'in urettigi struct.

if nargin < 2, dosyaOneki = ''; end

path  = kayit.path;
model = kayit.model;
t  = kayit.t;
P  = model.getPos(kayit.X);
Vv = model.getVel(kayit.X);

%% ---- Figur 1: 3D sahne --------------------------------------------------
f1 = figure('Name', 'Sahne', 'Color', 'w', 'Position', [60 60 840 630]);
tp = linspace(0, path.T, 500);
Pg = path.position(tp);
plot3(Pg(1,:), Pg(2,:), Pg(3,:), '-', 'Color', [.7 .7 .7], 'LineWidth', 1);
hold on; grid on;
ts = linspace(0, t(end), 300);
Ps = path.position(ts);
plot3(Ps(1,:), Ps(2,:), Ps(3,:), 'g-', 'LineWidth', 2.4);
plot3(P(1,:), P(2,:), P(3,:), 'b-', 'LineWidth', 1.8);
plot3(P(1,1), P(2,1), P(3,1), 'bs', 'MarkerFaceColor', 'b', 'MarkerSize', 9);
pg0 = path.position(0);
plot3(pg0(1), pg0(2), pg0(3), 'gs', 'MarkerFaceColor', 'g', 'MarkerSize', 9);
plot3(P(1,end), P(2,end), P(3,end), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 16);
axis equal; view(-30, 25);
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
legend('UGV yolu', 'UGV''nin gittigi kisim', 'UAV trajektorisi', ...
       'UAV baslangic', 'UGV baslangic', 'bulusma', 'Location', 'best');
title(sprintf('Kapali dongu bulusma  (t = %.2f s,  pos err = %.0f mm)', ...
      t(end), 1000 * norm(P(:,end) - path.position(t(end)))));

%% ---- Figur 2: analiz panosu ---------------------------------------------
f2 = figure('Name', 'Analiz', 'Color', 'w', 'Position', [110 110 1060 700]);

subplot(2,2,1);
dRel = vecnorm(P - path.position(t));
semilogy(t, max(dRel, 1e-4), 'b-', 'LineWidth', 1.4); hold on; grid on;
yline(kayit.posTol, 'r--', 'tolerans');
xlabel('t [s]'); ylabel('[m]');
title('UAV-UGV mesafesi (log olcek)');

subplot(2,2,2);
plot(t, vecnorm(Vv), 'b-', 'LineWidth', 1.4); hold on; grid on;
yline(kayit.vMax, 'r--', 'v_{max}');
yline(kayit.ugvSpeed, 'g--', 'V (UGV)');
xlabel('t [s]'); ylabel('[m/s]');
title('UAV surati -- tam V''de bitmeli');

subplot(2,2,3);
tU = t(1:size(kayit.U, 2));
plot(tU, vecnorm(kayit.U), 'b-', 'LineWidth', 1.2); hold on; grid on;
yline(kayit.aMax, 'r--', 'a_{max}');
xlabel('t [s]'); ylabel('[m/s^2]');
title('Uygulanan ivme buyuklugu');

subplot(2,2,4);
plot(kayit.solveMs, 'b.-'); hold on; grid on;
yline(1000 * kayit.dtReplan, 'r--', 'periyot butcesi');
xlabel('cozum #'); ylabel('[ms]');
title(sprintf('Cozum sureleri (ort %.0f ms, max %.0f ms)', ...
      mean(kayit.solveMs), max(kayit.solveMs)));

%% ---- PNG kaydi ----------------------------------------------------------
if ~isempty(dosyaOneki)
    on = string(dosyaOneki);
    exportgraphics(f1, on + "_sahne.png",  'Resolution', 300);
    exportgraphics(f2, on + "_analiz.png", 'Resolution', 300);
    fprintf('kaydedildi: %s_sahne.png, %s_analiz.png\n', on, on);
end
end
