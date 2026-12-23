function animateInterception(kayit, videoFile)
%ANIMATEINTERCEPTION  Bulusma kosumunu canlandirir (Step 7).
%
%   viz.animateInterception(kayit)              % ekranda oynat
%   viz.animateInterception(kayit, 'ucus.mp4')  % ayrica mp4 kaydet
%
%   kayit: basit_replanning.m'in sonunda uretilen struct
%          (veya: load('son_kosum.mat') ile geri yuklenen hali).
%
%   Sahnede dort sey var:
%     mavi nokta + iz     : UAV
%     yesil kare + iz     : UGV (yol uzerinde sabit suratle)
%     kirmizi kesikli     : o anki AKTIF plan -- her replan'de tazelenir;
%                           replanning'in "dusunme surecini" gozle gorursun
%     kirmizi yildiz      : bulusma (sonda)
%
%   Not: 3D (nDim = 3) kosumlar icin yazilmistir.

if nargin < 2, videoFile = ''; end

path  = kayit.path;
model = kayit.model;
t     = kayit.t;
P     = model.getPos(kayit.X);

% ---- sabit sahne sinirlari (kamera zipiramasin) -------------------------
tp   = linspace(0, path.T, 400);
Pg   = path.position(tp);
allP = [P, Pg];
pad  = 2;
xl = [min(allP(1,:))-pad, max(allP(1,:))+pad];
yl = [min(allP(2,:))-pad, max(allP(2,:))+pad];
zl = [min(allP(3,:))-pad, max(allP(3,:))+pad];

fig = figure('Name', 'Interception animation', 'Color', 'w', ...
             'Position', [80 80 900 650]);
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on');
plot3(ax, Pg(1,:), Pg(2,:), Pg(3,:), '-', 'Color', [.75 .75 .75]);
hPlan = plot3(ax, nan, nan, nan, 'r--', 'LineWidth', 1.1);
hTrU  = plot3(ax, nan, nan, nan, 'b-',  'LineWidth', 1.5);
hTrG  = plot3(ax, nan, nan, nan, 'g-',  'LineWidth', 2.2);
hUav  = plot3(ax, nan, nan, nan, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 8);
hUgv  = plot3(ax, nan, nan, nan, 'gs', 'MarkerFaceColor', 'g', 'MarkerSize', 9);
axis(ax, 'equal');
xlim(ax, xl); ylim(ax, yl); zlim(ax, zl);
view(ax, -30, 25);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
legend([hUav, hUgv, hPlan], {'UAV', 'UGV', 'aktif plan'}, ...
       'Location', 'northeast');

% aktif plani hizli bulmak icin: her planin baslangic zamani
planT0 = cellfun(@(pl) pl.tNodes(1), kayit.plans);

% ---- video ---------------------------------------------------------------
vid = [];
if ~isempty(videoFile)
    vid = VideoWriter(videoFile, 'MPEG-4');
    vid.FrameRate = 30;
    open(vid);
end

% ---- oynatma: 30 fps, gercek zaman hizinda -------------------------------
frameDt = 1/30;
tFrames = t(1):frameDt:t(end);

for tF = tFrames
    k = find(t <= tF, 1, 'last');
    j = find(planT0 <= tF, 1, 'last');

    set(hUav, 'XData', P(1,k), 'YData', P(2,k), 'ZData', P(3,k));
    pg = path.position(tF);
    set(hUgv, 'XData', pg(1), 'YData', pg(2), 'ZData', pg(3));
    set(hTrU, 'XData', P(1,1:k), 'YData', P(2,1:k), 'ZData', P(3,1:k));
    Ptr = path.position(linspace(0, tF, 120));
    set(hTrG, 'XData', Ptr(1,:), 'YData', Ptr(2,:), 'ZData', Ptr(3,:));
    if ~isempty(j)
        PP = kayit.plans{j}.P;
        set(hPlan, 'XData', PP(1,:), 'YData', PP(2,:), 'ZData', PP(3,:));
    end
    title(ax, sprintf('t = %5.2f s   |   mesafe = %5.2f m', ...
                      tF, norm(P(:,k) - pg)));

    if isempty(vid)
        drawnow limitrate;
    else
        drawnow;
        writeVideo(vid, getframe(fig));
    end
end

% ---- bulusma vurgusu -----------------------------------------------------
plot3(ax, P(1,end), P(2,end), P(3,end), 'rp', ...
      'MarkerFaceColor', 'r', 'MarkerSize', 16);
set(hPlan, 'XData', nan, 'YData', nan, 'ZData', nan);
title(ax, sprintf('BULUSMA!  t = %.2f s', t(end)));
drawnow;

if ~isempty(vid)
    lastFrame = getframe(fig);
    for i = 1:30                       % son kareyi 1 sn dondur
        writeVideo(vid, lastFrame);
    end
    close(vid);
    fprintf('video kaydedildi: %s\n', videoFile);
end
end
