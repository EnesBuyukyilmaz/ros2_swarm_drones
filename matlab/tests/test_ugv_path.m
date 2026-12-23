%TEST_UGV_PATH Verification for the UGVPath module (Step 2).
%
%   Checks, in order:
%     (1) the refit spline passes through all waypoints,
%     (2) speed |v_g(t)| equals V along the WHOLE path (the core claim),
%     (3) velocity is consistent: v_g matches the finite difference of
%         position, i.e. the vector really is tangent,
%     (4) acceleration matches the finite difference of velocity and is
%         perpendicular to velocity (purely centripetal, since d/dt
%         (v.v) = 2 v.a = 0 when speed is constant),
%     (5) feasibility preview: kappa_max * V^2 vs. the UAV's aMax.
%
%   Expected magnitudes: (1)-(2) around 1e-6 or below, (3)-(4) limited
%   by the finite-difference step, roughly 1e-5 .. 1e-3.

clear; clc; close all;

% make project root visible regardless of current folder
projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(projRoot);

cfg  = config();
path = ugv.UGVPath(cfg.ugv.waypoints, cfg.ugv.speed, cfg.ugv.sGrid);

fprintf('Path length L = %.3f m,  duration T = %.3f s\n\n', path.L, path.T);

t  = linspace(0, path.T, 4001);
P  = path.position(t);
Vv = path.velocity(t);
Aa = path.acceleration(t);

% (1) waypoint interpolation: evaluate exactly at waypoint arrival times
Pwp   = path.position(path.tWaypoints);
wpErr = max(vecnorm(Pwp - cfg.ugv.waypoints));
fprintf('(1) max waypoint error          : %.2e m\n', wpErr);

% (2) constant speed along the whole path
spd = vecnorm(Vv);
fprintf('(2) max | |v_g| - V |           : %.2e m/s\n', ...
        max(abs(spd - cfg.ugv.speed)));

% (3) tangency: centered finite difference of position vs. velocity
dt  = t(2) - t(1);
Vfd = (P(:, 3:end) - P(:, 1:end-2)) / (2*dt);
fprintf('(3) max | v_g - dp/dt (FD) |    : %.2e m/s\n', ...
        max(vecnorm(Vv(:, 2:end-1) - Vfd)));

% (4) acceleration: FD of velocity + orthogonality v.a ~ 0
Afd = (Vv(:, 3:end) - Vv(:, 1:end-2)) / (2*dt);
fprintf('(4) max | a_g - dv/dt (FD) |    : %.2e m/s^2\n', ...
        max(vecnorm(Aa(:, 2:end-1) - Afd)));
fprintf('    max | v_g . a_g |           : %.2e (centripetal => ~0)\n', ...
        max(abs(dot(Vv, Aa))));

% (5) feasibility preview for the UAV
kapMax = max(path.curvature(t));
fprintf('\n(5) kappa_max = %.3f 1/m  ->  a_g,max = kappa_max*V^2 = %.3f m/s^2\n', ...
        kapMax, kapMax * cfg.ugv.speed^2);
fprintf('    UAV aMax = %.1f m/s^2  ->  %s\n', cfg.uav.aMax, ...
        string(cfg.uav.aMax > kapMax * cfg.ugv.speed^2 * 1.2) + " (want true)");

%% ---- plots -------------------------------------------------------------
figure('Name', 'UGVPath verification', 'Position', [80 80 1100 750]);

subplot(2,2,1);
plot3(P(1,:), P(2,:), P(3,:), 'b-', 'LineWidth', 1.3); hold on; grid on;
plot3(cfg.ugv.waypoints(1,:), cfg.ugv.waypoints(2,:), ...
      cfg.ugv.waypoints(3,:), 'ro', 'MarkerFaceColor', 'r');
idx = 1:400:numel(t);
quiver3(P(1,idx), P(2,idx), P(3,idx), ...
        Vv(1,idx), Vv(2,idx), Vv(3,idx), 0.5, 'k');
axis equal; view(2);
title('Path, waypoints, velocity vectors (equal length!)');
xlabel('x [m]'); ylabel('y [m]');

subplot(2,2,2);
plot(t, spd, 'LineWidth', 1.3); grid on;
yline(cfg.ugv.speed, 'r--', 'V');
ylim(cfg.ugv.speed + [-0.01, 0.01]);
title('|v_g(t)| -- constant-speed check');
xlabel('t [s]'); ylabel('[m/s]');

subplot(2,2,3);
plot(t, path.heading(t), 'LineWidth', 1.3); grid on;
title('heading \psi(t) -- direction DOES change');
xlabel('t [s]'); ylabel('[rad]');

subplot(2,2,4);
plot(t, vecnorm(Aa), 'LineWidth', 1.3); grid on;
title('|a_g(t)| = \kappa(s) V^2 -- centripetal only');
xlabel('t [s]'); ylabel('[m/s^2]');
