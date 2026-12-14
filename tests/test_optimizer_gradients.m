%TEST_OPTIMIZER_GRADIENTS  Verify analytic gradients of the NLP (Step 5).
%
%   Compares every analytic derivative in TrajectoryOptimizer against
%   central finite differences at a randomly perturbed point:
%     - objective gradient dJ/dz
%     - inequality Jacobian dc/dz
%     - equality Jacobian dceq/dz (defects + terminal, incl. the
%       -v_g / -a_g columns coming from UGVPath)
%
%   Central differences with step 1e-6 are accurate to ~1e-9, so any
%   analytic-derivation bug shows up orders of magnitude above the
%   PASS threshold of 1e-5.

clear; clc;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(projRoot);

cfg   = config();
path  = ugv.UGVPath(cfg.ugv.waypoints, cfg.ugv.speed, cfg.ugv.sGrid);
model = uav.UAVModel(cfg.nDim, cfg.uav.vMax, cfg.uav.aMax);
opt   = planner.TrajectoryOptimizer(model, path, cfg.plan);

x0 = [cfg.uav.p0; cfg.uav.v0];
t0 = 0;
tfMax = path.T - t0 - 1e-6;

guess = planner.initialGuess(model, path, x0, t0, cfg.plan.N, ...
                             cfg.plan.tfMin, tfMax);

rng(1);                                   % reproducible perturbation
z = opt.pack(guess.X, guess.U, guess.tf);
z = z + 0.05 * randn(size(z));
z(end) = guess.tf;                        % keep tf in the valid window

%% ---- analytic ----------------------------------------------------------
[J, gJ]            = opt.costFcn(z);
[c, ceq, gc, gceq] = opt.nonlcon(z, t0);

%% ---- central finite differences ---------------------------------------
d  = 1e-6;
nz = numel(z);
gJfd   = zeros(nz, 1);
JcFD   = zeros(numel(c),   nz);
JeqFD  = zeros(numel(ceq), nz);

for i = 1:nz
    e = zeros(nz, 1);  e(i) = d;
    Jp = opt.costFcn(z + e);
    Jm = opt.costFcn(z - e);
    gJfd(i) = (Jp - Jm) / (2*d);

    [cp, ceqp] = opt.nonlcon(z + e, t0);
    [cm, ceqm] = opt.nonlcon(z - e, t0);
    JcFD(:,  i) = (cp   - cm)   / (2*d);
    JeqFD(:, i) = (ceqp - ceqm) / (2*d);
end

%% ---- compare -----------------------------------------------------------
errJ   = max(abs(gJ  - gJfd));
errC   = max(abs(gc'   - JcFD),  [], 'all');
errCeq = max(abs(gceq' - JeqFD), [], 'all');

tol = 1e-5;
fprintf('objective gradient   max err : %.2e\n', errJ);
fprintf('inequality Jacobian  max err : %.2e\n', errC);
fprintf('equality Jacobian    max err : %.2e\n', errCeq);
fprintf('\n%s (tolerance %.0e)\n', ...
        string(max([errJ, errC, errCeq]) < tol) + " = PASS", tol);
