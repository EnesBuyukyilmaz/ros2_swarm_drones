%MAIN_SINGLE_SOLVE  Step 5 entry point: one rendezvous optimization.
%
%   Static scenario: UAV at cfg.uav.p0/v0, UGV starts its path at t0=0.
%   Solves the free-final-time NLP once, prints diagnostics, replays
%   the optimized control law through the RK4 plant as an independent
%   cross-check, and plots the result.
%
%   What to look for:
%     - exitflag 1 or 2, terminal errors at ConstraintTolerance level
%     - "discretization gap": collocation vs true integration; mm-level
%       for N = 30, shrinks ~N^2 if you raise cfg.plan.N
%     - acceleration magnitude riding a_max early (min-time signature),
%       UAV speed ending EXACTLY at the UGV speed V

clear; clc; close all;

addpath(fileparts(mfilename('fullpath')));   % project root

cfg   = config();
path  = ugv.UGVPath(cfg.ugv.waypoints, cfg.ugv.speed, cfg.ugv.sGrid);
model = uav.UAVModel(cfg.nDim, cfg.uav.vMax, cfg.uav.aMax, cfg.uav.vzUpMax, cfg.uav.vzDownMax);
opt   = planner.TrajectoryOptimizer(model, path, cfg.plan);

x0 = [cfg.uav.p0; cfg.uav.v0];
t0 = 0;

%% ---- solve -------------------------------------------------------------
sol = opt.solve(x0, t0);

fprintf('exitflag      : %d   (%d iterations)\n', sol.exitflag, sol.iterations);
fprintf('tf*           : %.4f s\n', sol.tf);
fprintf('solve time    : %.3f s (cold start)\n', sol.solveTime);
fprintf('max defect    : %.2e\n', sol.maxDefect);
fprintf('terminal pos  : %.2e m\n', sol.termPosErr);
fprintf('terminal vel  : %.2e m/s\n', sol.termVelErr);
fprintf('max ineq viol : %.2e\n', sol.maxIneqViol);
fprintf('intercept at  : [%.2f, %.2f, %.2f] m\n\n', sol.pIntercept);

%% ---- independent cross-check: replay control through RK4 plant ---------
[tSim, Xsim] = model.simulate(x0, @(t, x) sol.uFcn(t), ...
                              [t0, t0 + sol.tf], 1e-3);
pGap = norm(model.getPos(Xsim(:,end)) - path.position(t0 + sol.tf));
vGap = norm(model.getVel(Xsim(:,end)) - path.velocity(t0 + sol.tf));
fprintf('discretization gap (RK4 replay): pos %.2e m, vel %.2e m/s\n', ...
        pGap, vGap);

%% ---- plots -------------------------------------------------------------
figure('Name', 'Single solve result', 'Position', [80 80 1150 750]);

% (1) 3D scene
subplot(2,2,1);
tPath = linspace(0, path.T, 600);
Pug   = path.position(tPath);
plot3(Pug(1,:), Pug(2,:), Pug(3,:), '-', 'Color', [.6 .6 .6]); hold on; grid on;
tSeg = linspace(t0, t0 + sol.tf, 200);
Pseg = path.position(tSeg);
plot3(Pseg(1,:), Pseg(2,:), Pseg(3,:), 'g-', 'LineWidth', 2.2);
Puav = model.getPos(sol.X);
plot3(Puav(1,:), Puav(2,:), Puav(3,:), 'b.-', 'LineWidth', 1.4);
plot3(x0(1), x0(2), x0(3), 'bs', 'MarkerFaceColor', 'b', 'MarkerSize', 9);
pgs = path.position(t0);
plot3(pgs(1), pgs(2), pgs(3), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
plot3(sol.pIntercept(1), sol.pIntercept(2), sol.pIntercept(3), ...
      'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 14);
axis equal; view(-30, 25);
legend('UGV path', 'UGV segment [t_0, t_0+t_f]', 'UAV plan', ...
       'UAV start', 'UGV start', 'intercept', 'Location', 'best');
title(sprintf('Rendezvous plan, t_f^* = %.2f s', sol.tf));
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');

% (2) speed profile
subplot(2,2,2);
spd = vecnorm(model.getVel(sol.X));
plot(sol.tNodes, spd, 'b.-', 'LineWidth', 1.3); hold on; grid on;
yline(cfg.uav.vMax, 'r--', 'v_{max}');
yline(cfg.ugv.speed, 'g--', 'V (UGV)');
title('UAV speed -- must END at V');
xlabel('t [s]'); ylabel('[m/s]');

% (3) acceleration magnitude
subplot(2,2,3);
acc = vecnorm(sol.U);
plot(sol.tNodes, acc, 'b.-', 'LineWidth', 1.3); hold on; grid on;
yline(cfg.uav.aMax, 'r--', 'a_{max}');
ylim([0, 1.15*cfg.uav.aMax]);
title('|u(t)| -- rides the limit (min-time signature)');
xlabel('t [s]'); ylabel('[m/s^2]');

% (4) UAV-UGV distance during the RK4 replay
subplot(2,2,4);
dRel = vecnorm(model.getPos(Xsim) - path.position(tSim));
semilogy(tSim, max(dRel, 1e-6), 'b-', 'LineWidth', 1.3); grid on;
title('||p_{uav} - p_{ugv}|| (RK4 replay, log scale)');
xlabel('t [s]'); ylabel('[m]');
