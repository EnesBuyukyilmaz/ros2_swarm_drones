%MAIN_REPLANNING  Step 6 entry point: closed-loop replanning simulation.
%
%   The planner flies the UAV toward the moving UGV while an UNKNOWN
%   wind disturbance pushes the plant around. The planner is never told
%   about the wind -- every 50 ms it simply re-solves from the measured
%   state, which is exactly how the error gets cancelled.
%
%   What to look for in the output:
%     - landed = true, touchdown slightly later than the nominal
%       single-solve tf (the wind costs a little time)
%     - t_go history: a straight line of slope -1 with small
%       corrections; each replan shaves ~dtReplan off the remainder
%     - warm-start solve times: a few ms vs. the cold start's
%       hundreds of ms -- the payoff of shiftGuess
%
%   Experiments to try:
%     - set cfg.sim.disturbance to zeros -> compare t_go straightness
%     - crank the wind up until the system starts missing (rescue
%       replans appear), find the robustness margin

clear; clc; close all;

addpath(fileparts(mfilename('fullpath')));   % project root

cfg = config();

% ---- experiment: unknown wind (planner is NOT told) ---------------------
cfg.sim.disturbance = @(t, x) [ 0.4 + 0.3*sin(0.6*t);
                               -0.3;
                                0.15*cos(0.9*t) ];

path  = ugv.UGVPath(cfg.ugv.waypoints, cfg.ugv.speed, cfg.ugv.sGrid);
model = uav.UAVModel(cfg.nDim, cfg.uav.vMax, cfg.uav.aMax, cfg.uav.vzUpMax, cfg.uav.vzDownMax);
opt   = planner.TrajectoryOptimizer(model, path, cfg.plan);
rsim  = sim.ReplanningSimulator(model, path, opt, cfg);

x0 = [cfg.uav.p0; cfg.uav.v0];
t0 = 0;

%% ---- run ----------------------------------------------------------------
log = rsim.run(x0, t0);

fprintf('landed        : %s\n', string(log.landed));
fprintf('touchdown t   : %.3f s\n', log.tEnd);
fprintf('final pos err : %.4f m   (tol %.2f)\n', log.finalPosErr, cfg.sim.posTol);
fprintf('final vel err : %.4f m/s (tol %.2f)\n', log.finalVelErr, cfg.sim.velTol);
fprintf('replans       : %d  (rejected: %d)\n', numel(log.rp.t), log.nFail);
warmMs = log.rp.solveTime(2:end) * 1000;
fprintf('solve time    : cold %.0f ms | warm mean %.1f ms, max %.1f ms\n', ...
        log.rp.solveTime(1)*1000, mean(warmMs), max(warmMs));

%% ---- quick-look plots (full animation comes in Step 7) ------------------
figure('Name', 'Replanning result', 'Position', [80 80 1150 750]);

% (1) 3D scene: actual flown trajectory
subplot(2,2,1);
tPath = linspace(0, path.T, 600);
Pug = path.position(tPath);
plot3(Pug(1,:), Pug(2,:), Pug(3,:), '-', 'Color', [.6 .6 .6]); hold on; grid on;
Puav = model.getPos(log.X);
plot3(Puav(1,:), Puav(2,:), Puav(3,:), 'b-', 'LineWidth', 1.6);
plot3(x0(1), x0(2), x0(3), 'bs', 'MarkerFaceColor', 'b', 'MarkerSize', 9);
pEnd = path.position(log.tEnd);
plot3(pEnd(1), pEnd(2), pEnd(3), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 14);
axis equal; view(-30, 25);
legend('UGV path', 'UAV flown', 'UAV start', 'touchdown', 'Location', 'best');
title(sprintf('Closed loop under wind, touchdown at %.2f s', log.tEnd));
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');

% (2) relative distance, log scale
subplot(2,2,2);
dRel = vecnorm(model.getPos(log.X) - path.position(log.t));
semilogy(log.t, max(dRel, 1e-4), 'b-', 'LineWidth', 1.3); hold on; grid on;
yline(cfg.sim.posTol, 'r--', 'posTol');
title('||p_{uav} - p_{ugv}|| over time');
xlabel('t [s]'); ylabel('[m]');

% (3) time-to-go history: slope -1 is the health signature
subplot(2,2,3);
plot(log.rp.t, log.rp.tf, 'b.-', 'LineWidth', 1.1); hold on; grid on;
plot(log.rp.t, log.rp.tf(1) - (log.rp.t - log.rp.t(1)), 'k--');
rej = ~log.rp.accepted;
if any(rej)
    plot(log.rp.t(rej), log.rp.tf(rej), 'rx', 'MarkerSize', 8, 'LineWidth', 1.5);
end
legend('t_{go} of active plan', 'ideal slope -1', 'rejected solves', ...
       'Location', 'northeast');
title('Time-to-go per replan');
xlabel('t [s]'); ylabel('[s]');

% (4) solver timing
subplot(2,2,4);
plot(log.rp.t(2:end), warmMs, 'b.-'); hold on; grid on;
plot(log.rp.t(1), log.rp.solveTime(1)*1000, 'ro', 'MarkerFaceColor', 'r');
legend('warm starts', 'cold start', 'Location', 'northeast');
title('fmincon solve time per replan');
xlabel('t [s]'); ylabel('[ms]');
