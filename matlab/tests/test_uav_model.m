%TEST_UAV_MODEL  Verification for the UAVModel module (Step 3).
%
%   Two tests:
%     Test A: Constant acceleration command.
%             Analytic solution exists (parabola), both RK4 and ode45
%             must match it to numerical precision.
%
%     Test B: Time-varying sinusoidal acceleration.
%             No simple closed form; RK4 (dt = 0.01) is compared
%             against ode45 (tight tolerances) as the reference.
%
%   Expected results:
%     Test A errors ~ 1e-13 (RK4 is exact for polynomials)
%     Test B errors ~ 1e-07 (RK4 4th-order truncation at dt = 0.01)

clear; clc; close all;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(projRoot);

cfg   = config();
model = uav.UAVModel(cfg.nDim, cfg.uav.vMax, cfg.uav.aMax);

fprintf('UAV model: %dD, vMax = %.1f m/s, aMax = %.1f m/s^2\n\n', ...
        cfg.nDim, cfg.uav.vMax, cfg.uav.aMax);

%% ========================================================================
%  TEST A: constant acceleration -- analytic check
%  ========================================================================
fprintf('--- Test A: constant acceleration ---\n');

p0 = [1; 2; 3];
v0 = [0.5; -0.3; 0.1];
x0 = [p0; v0];
uConst = [0.8; -0.5; 0.3];      % constant command
uFcnA  = @(t, x) uConst;        % control law ignoring state

tSpan = [0, 5];
dt    = 0.01;

% RK4
[tRK4, X_RK4] = model.simulate(x0, uFcnA, tSpan, dt);

% ode45
[t45,  X_45]  = model.simulateODE45(x0, uFcnA, tSpan);

% analytic: p(t) = p0 + v0*t + 0.5*u*t^2,  v(t) = v0 + u*t
X_exact = zeros(6, numel(tRK4));
for i = 1:numel(tRK4)
    ti = tRK4(i);
    X_exact(:,i) = [p0 + v0*ti + 0.5*uConst*ti^2;
                     v0 + uConst*ti];
end

% compare at final time
errRK4  = norm(X_RK4(:,end) - X_exact(:,end));
X45end  = interp1(t45', X_45', tRK4(end))';  % ode45 at same final time
err45   = norm(X45end - X_exact(:,end));

fprintf('  RK4    vs analytic (final): %.2e\n', errRK4);
fprintf('  ode45  vs analytic (final): %.2e\n', err45);

%% ========================================================================
%  TEST B: sinusoidal acceleration -- RK4 vs ode45
%  ========================================================================
fprintf('\n--- Test B: sinusoidal acceleration ---\n');

omega  = 2.0;
ampU   = 1.5;   % amplitude, stays within aMax = 4
uFcnB  = @(t, x) ampU * [sin(omega*t); cos(omega*t); sin(2*omega*t)];

[tRK4b, X_RK4b] = model.simulate(x0, uFcnB, tSpan, dt);
[t45b,  X_45b]   = model.simulateODE45(x0, uFcnB, tSpan);

% interpolate ode45 onto RK4 time grid for point-wise comparison
X_45_interp = interp1(t45b', X_45b', tRK4b', 'spline')';

errMax = max(vecnorm(X_RK4b - X_45_interp));
errEnd = norm(X_RK4b(:,end) - X_45_interp(:,end));

fprintf('  RK4 vs ode45  max over path : %.2e\n', errMax);
fprintf('  RK4 vs ode45  at final time : %.2e\n', errEnd);

%% ========================================================================
%  TEST C: limit checking
%  ========================================================================
fprintf('\n--- Test C: constraint check ---\n');

% build a fake trajectory that violates speed limit
Xfake = X_RK4b;
Ufake = zeros(3, size(X_RK4b, 2));
for i = 1:size(Xfake, 2)
    Ufake(:,i) = uFcnB(tRK4b(i), Xfake(:,i));
end
[vV, uV] = model.checkLimits(Xfake, Ufake);
fprintf('  speed violation  : %.3f m/s  (0 = feasible)\n', vV);
fprintf('  accel violation  : %.3f m/s^2 (0 = feasible)\n', uV);

%% ========================================================================
%  PLOTS
%  ========================================================================
figure('Name', 'UAVModel verification', 'Position', [100 100 1100 700]);

% 3D trajectory comparison
subplot(2,2,1);
P_rk4 = model.getPos(X_RK4b);
P_45  = model.getPos(X_45_interp);
plot3(P_rk4(1,:), P_rk4(2,:), P_rk4(3,:), 'b-', 'LineWidth', 1.5); hold on;
plot3(P_45(1,:),  P_45(2,:),  P_45(3,:),  'r--', 'LineWidth', 1);
plot3(p0(1), p0(2), p0(3), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
grid on; axis equal;
legend('RK4', 'ode45', 'start', 'Location', 'best');
title('Test B: 3D trajectory');
xlabel('x'); ylabel('y'); zlabel('z');

% position error over time
subplot(2,2,2);
posErr = vecnorm(P_rk4 - P_45);
plot(tRK4b, posErr, 'LineWidth', 1.3); grid on;
title('Position error: RK4 vs ode45');
xlabel('t [s]'); ylabel('error [m]');

% speed profile
subplot(2,2,3);
spdRK4 = vecnorm(model.getVel(X_RK4b));
plot(tRK4b, spdRK4, 'b-', 'LineWidth', 1.3); hold on; grid on;
yline(cfg.uav.vMax, 'r--', 'v_{max}');
title('Speed profile (Test B)');
xlabel('t [s]'); ylabel('[m/s]');

% acceleration magnitude
subplot(2,2,4);
accMag = vecnorm(Ufake);
plot(tRK4b, accMag, 'b-', 'LineWidth', 1.3); hold on; grid on;
yline(cfg.uav.aMax, 'r--', 'a_{max}');
title('Acceleration magnitude (Test B)');
xlabel('t [s]'); ylabel('[m/s^2]');
