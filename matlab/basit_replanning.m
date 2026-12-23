%BASIT_REPLANNING  Step 5'i dongude cagirmanin en yalin hali.
%
%   Fikir tek cumle: her 50 ms'de bir, drone'un O ANKI durumundan
%   Step 5 cozucusunu cagir, cikan planin ilk 50 ms'sini uygula,
%   tekrarla. Baska hicbir sey yok.
%
%   Bilerek cikarilanlar (gerekirse sonra eklenir): detayli log,
%   ilerleme satirlari, plan-suresi-dolarsa-kurtarma (rescue).
%
%   Kosum sonunda 'kayit' struct'i uretilir ve son_kosum.mat'a
%   kaydedilir. Gorsellestirme (Step 7):
%       viz.plotResults(kayit)
%       viz.animateInterception(kayit)
%       viz.animateInterception(kayit, 'ucus.mp4')

clear; clc; close all;
addpath(fileparts(mfilename('fullpath')));   % proje koku

cfg = config();
cfg.plan.N = 15;                 % kucuk problem = hizli cozum

path  = ugv.UGVPath(cfg.ugv.waypoints, cfg.ugv.speed, cfg.ugv.sGrid);
model = uav.UAVModel(cfg.nDim, cfg.uav.vMax, cfg.uav.aMax, cfg.uav.vzUpMax, cfg.uav.vzDownMax);
opt   = planner.TrajectoryOptimizer(model, path, cfg.plan);

% Ruzgar: ILK kosumda KAPALI tut, temiz bir basari gor.
% Sonra alttaki ikinci satiri acip gercek testi yap.
ruzgar = @(t, x) [0; 0; 0];
% ruzgar = @(t, x) [0.4 + 0.3*sin(0.6*t); -0.3; 0.15*cos(0.9*t)];

dt    = 0.05;                    % her 50 ms'de bir Step 5 cagrisi
dtSim = 0.01;                    % fizik (RK4) adimi

x = [cfg.uav.p0; cfg.uav.v0];    % drone'un GERCEK durumu
t = 0;

sol = opt.solve(x, t);           % ilk cozum (cold start, ~1 sn surebilir)
fprintf('ilk plan: tf = %.2f s\n', sol.tf);

T = [];  Xlog = [];  Ulog = [];  solveMs = [];      % kayit (grafik + animasyon)
plans = {struct('tNodes', sol.tNodes, 'P', model.getPos(sol.X))};
landed = false;

while t < path.T

    % --- 1) elimizdeki planla 50 ms ucus ------------------------------
    for i = 1:round(dt/dtSim)
        u = sol.uFcn(t);
        x = model.stepRK4(x, u + ruzgar(t, x), dtSim);
        t = t + dtSim;
        T(end+1) = t;             %#ok<SAGROW>
        Xlog(:,end+1) = x;        %#ok<SAGROW>
        Ulog(:,end+1) = u;        %#ok<SAGROW>
    end

    % --- 2) indik mi? ---------------------------------------------------
    pErr = norm(model.getPos(x) - path.position(t));
    vErr = norm(model.getVel(x) - path.velocity(t));
    if pErr < 0.05 && vErr < 0.20
        landed = true;
        break;
    end

    % --- 3) plan bitmek uzereyse artik COZME, sonuna kadar uc ------------
    tKalan = (sol.t0 + sol.tf) - t;
    if tKalan < 0.3 || (path.T - t) < 0.5
        continue;                % cozum yok, ucus devam
    end

    % --- 4) STEP 5'I TEKRAR CAGIR: guncel durum, guncel zaman ------------
    % Onceki cozumu baslangic tahmini olarak veriyoruz; fmincon
    % "neredeyse dogru" noktadan baslayinca birkac iterasyonda biter.
    tahmin = struct('X', sol.X, 'U', sol.U, 'tf', tKalan);
    tic;
    yeni = opt.solve(x, t, tahmin);
    solveMs(end+1) = toc * 1000;  %#ok<SAGROW>
    if yeni.exitflag > 0
        sol = yeni;              % basarili -> taze plan
        plans{end+1} = struct('tNodes', sol.tNodes, ...
                              'P', model.getPos(sol.X));  %#ok<SAGROW>
    end                          % basarisiz -> eski planla devam (2 satirlik sigorta)
end

%% ---- ozet ---------------------------------------------------------------
fprintf('landed  : %s  (t = %.2f s)\n', string(landed), t);
fprintf('pos err : %.3f m  |  vel err : %.3f m/s\n', pErr, vErr);
fprintf('cozum   : %d adet | ort %.0f ms | max %.0f ms\n', ...
        numel(solveMs), mean(solveMs), max(solveMs));

%% ---- kayit (Step 7 gorsellestirme icin) ---------------------------------
kayit = struct('t', T, 'X', Xlog, 'U', Ulog, 'path', path, 'model', model, ...
               'plans', {plans}, 'solveMs', solveMs, 'landed', landed, ...
               'posTol', 0.05, 'velTol', 0.20, 'vMax', cfg.uav.vMax, ...
               'aMax', cfg.uav.aMax, 'ugvSpeed', cfg.ugv.speed, 'dtReplan', dt);
save('son_kosum.mat', 'kayit');
fprintf('kayit hazir -> viz.plotResults(kayit)  |  viz.animateInterception(kayit)\n');
P = model.getPos(Xlog);          % asagidaki hizli grafik icin

%% ---- grafik -------------------------------------------------------------
figure('Name', 'Basit replanning');
tp = linspace(0, path.T, 400);
Pg = path.position(tp);
plot3(Pg(1,:), Pg(2,:), Pg(3,:), '-', 'Color', [.6 .6 .6]); hold on; grid on;
plot3(P(1,:), P(2,:), P(3,:), 'b-', 'LineWidth', 1.6);
pe = path.position(t);
plot3(pe(1), pe(2), pe(3), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 14);
axis equal; view(-30, 25);
legend('UGV yolu', 'UAV', 'bulusma noktasi', 'Location', 'best');
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
title(sprintf('landed = %s,  t = %.2f s', string(landed), t));
