%PLOT_DRONE_VIEW  UGV'yi ve yolunu drone'un GPS'i, heading'i ve AprilTag ile konumlandirir.
%
%   Once anlik kayit al (ROS tarafinda, drone havada ve tag gorunurken):
%       python3 tools/record_snapshot.py --goal 150 -179.3
%   Sonra bu script'i calistir. Cikti: drone_view.png (2B), drone_view_3d.png (3B)

clear; clc; close all;
root = fileparts(mfilename('fullpath'));
addpath(root);

cfg  = config();
snap = ugv.loadSnapshot(fullfile(root, 'data', 'snapshot_latest.json'));
loc  = est.locateUgv(snap, cfg.est);

r2d = 180 / pi;
fprintf('drone (yerel ENU)      : (%.2f, %.2f, %.2f) m, heading %.1f deg (NED) = %.1f deg (ENU)\n', ...
        loc.drone.p, loc.drone.headingNed * r2d, loc.drone.yaw * r2d);
if loc.tagVisible
    fprintf('tag -> pad (NED)       : N %.2f, E %.2f, D %.2f m\n', loc.relNed);
end
fprintf('UGV  AprilTag          : (%.2f, %.2f)   [kaynak: %s]\n', loc.ugv.p, loc.ugv.source);
fprintf('UGV  kendi GPS/EKF     : (%.2f, %.2f)\n', loc.ugvSelf.p);
fprintf('kayma d (tag - GPS)    : (%.2f, %.2f) m, |d| = %.2f m\n', loc.offset, norm(loc.offset));
if ~isempty(loc.truth)
    fprintf('UGV  Gazebo gercek     : (%.2f, %.2f)  -> AprilTag hatasi %.2f m, GPS hatasi %.2f m\n', ...
            loc.truth.ugv, norm(loc.ugv.p - loc.truth.ugv), norm(loc.ugvSelf.p - loc.truth.ugv));
    if loc.tagVisible && isfield(loc.truth, 'pad')
        fprintf('pad  AprilTag - gercek : (%.2f, %.2f, %.2f) m\n', loc.pad - loc.truth.pad);
    end
end
fprintf('UGV yonu               : IMU %.1f, AprilTag %.1f, yol %.1f', ...
        loc.ugv.yaw * r2d, loc.ugvYawTag * r2d, loc.pathYaw * r2d);
if ~isempty(loc.truth), fprintf(', gercek %.1f', loc.truth.ugvYaw * r2d); end
fprintf(' deg (ENU)\n');
fprintf('yol                    : %.1f m, UGV s0 = %.2f m (yanal %.2f m), kalan %.1f m\n', ...
        loc.path.length, loc.s0, loc.lateral, loc.remaining);
fprintf('mod                    : %s -> UGV %.1f m/s (inis modu: %d)\n', loc.controller, loc.speed, loc.landing);

fig = viz.plotDroneView(loc);
exportgraphics(fig, fullfile(root, 'drone_view.png'), 'Resolution', 110);

fig3 = viz.plotDroneView3D(loc);
exportgraphics(fig3, fullfile(root, 'drone_view_3d.png'), 'Resolution', 110);
