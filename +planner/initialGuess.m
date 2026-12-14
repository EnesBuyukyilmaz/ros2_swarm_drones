function guess = initialGuess(model, path, x0, t0, N, tfMin, tfMax)
%INITIALGUESS  Cold-start guess for the rendezvous NLP.
%
%   guess = planner.initialGuess(model, path, x0, t0, N, tfMin, tfMax)
%
%   Strategy (cheap but effective):
%     1) tf0: coarse scan over [tfMin, tfMax]; pick the earliest tf at
%        which the UGV's predicted position is reachable at 80% of the
%        UAV's top speed (20% margin for the curved, limited-accel
%        reality). Floor it with the time needed to match the velocity
%        vector within aMax.
%     2) States: straight-line interpolation from x0 to the predicted
%        terminal state [p_g(t0+tf0); v_g(t0+tf0)].
%     3) Controls: the constant acceleration that realizes the velocity
%        change over tf0.
%
%   During replanning (Step 6) this is only used for the very first
%   solve; afterwards the previous solution is the warm start.

n  = model.nDim;
p0 = x0(1:n);
v0 = x0(n+1:end);

% --- 1) time-of-flight guess -------------------------------------------
tfGrid = linspace(tfMin, tfMax, 400);
dist   = vecnorm(path.position(t0 + tfGrid) - p0);
feas   = 0.8 * model.vMax * tfGrid >= dist;
idx    = find(feas, 1, 'first');
if isempty(idx)
    tf0 = 0.9 * tfMax;          % barely reachable -- aim late
else
    tf0 = tfGrid(idx);
end

vT  = path.velocity(t0 + tf0);
tf0 = max(tf0, 1.5 * norm(vT - v0) / model.aMax);   % velocity-match floor
tf0 = min(max(tf0, tfMin), tfMax);

% --- 2) straight-line state interpolation ------------------------------
pT    = path.position(t0 + tf0);
vT    = path.velocity(t0 + tf0);
alpha = (0:N) / N;
X = [p0 + (pT - p0) * alpha;
     v0 + (vT - v0) * alpha];

% --- 3) constant-acceleration control guess ----------------------------
U = repmat((vT - v0) / tf0, 1, N + 1);

guess = struct('X', X, 'U', U, 'tf', tf0);
end
