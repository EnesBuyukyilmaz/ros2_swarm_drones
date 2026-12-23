 classdef TrajectoryOptimizer < handle
%TRAJECTORYOPTIMIZER  Free-final-time rendezvous via direct collocation.
%
%   opt = planner.TrajectoryOptimizer(model, path, planCfg)
%   sol = opt.solve(x0, t0)            % cold start (planner.initialGuess)
%   sol = opt.solve(x0, t0, guess)     % warm start (guess.X, .U, .tf)
%
%   Implements the NLP of Step 4:
%
%     decision vector  z = [x_0..x_N, u_0..u_N, tf],  nz = (ns+nu)(N+1)+1
%     objective        J = tf + w*tf*(h/2)*sum_k c_k ||u_k||^2
%     defects          x_{k+1}-x_k-(h*tf/2)(f_k+f_{k+1}) = 0
%     terminal         p_N = p_g(t0+tf),  v_N = v_g(t0+tf)
%     path ineq.       ||v_k||^2 <= vMax^2 (k >= 1),  ||u_k||^2 <= aMax^2
%     bounds           x_0 fixed (lb=ub), box on v/u, tfMin<=tf<=T-t0,
%                      -vzDownMax <= v_z <= vzUpMax  (nDim = 3, z up)
%
%   All gradients are ANALYTIC (Step 4 derivations):
%     dJ/dtf = 1 + w*E,        dJ/du_k = w*tf*h*c_k*u_k
%     defect blocks Mk, Mk1, Bu;  d(defect_k)/dtf = -(h/2)(f_k+f_{k+1})
%     d(term_p)/dtf = -v_g,    d(term_v)/dtf = -a_g   <-- from UGVPath
%
%   costFcn/nonlcon/pack/unpack are public so the gradient-check test
%   can exercise them directly.

properties (SetAccess = private)
    model    % uav.UAVModel
    path     % ugv.UGVPath
    N        % number of collocation intervals
    w        % control-effort weight
    tfMin    % lower bound on time-to-go [s]
    opts     % optimoptions for fmincon (cold start)
    optsWarm % optimoptions for warm-started re-solves (== opts unless planCfg.solver)
    ixAll    % ns x (N+1), column k = z-indices of state x_{k-1}
    iuAll    % nu x (N+1), column k = z-indices of control u_{k-1}
    iTf      % z-index of tf
    nz       % total number of decision variables
end

properties
    lastSol  % most recent solution (warm-start cache for Step 6)
end

methods
    function obj = TrajectoryOptimizer(model, path, planCfg)
        obj.model = model;
        obj.path  = path;
        obj.N     = planCfg.N;
        obj.w     = planCfg.wEffort;
        obj.tfMin = planCfg.tfMin;

        n   = model.nDim;  ns = 2*n;  nu = n;  Np1 = obj.N + 1;
        obj.ixAll = reshape(1:ns*Np1, ns, Np1);
        obj.iuAll = ns*Np1 + reshape(1:nu*Np1, nu, Np1);
        obj.iTf   = (ns + nu)*Np1 + 1;
        obj.nz    = obj.iTf;

        obj.opts = optimoptions('fmincon', ...
            'Algorithm',                  'sqp', ...
            'SpecifyObjectiveGradient',   true, ...
            'SpecifyConstraintGradient',  true, ...
            'Display',                    'off', ...
            'MaxIterations',              300, ...
            'MaxFunctionEvaluations',     2e4, ...
            'ConstraintTolerance',        1e-8, ...
            'OptimalityTolerance',        1e-6, ...
            'StepTolerance',              1e-12);
        obj.optsWarm = obj.opts;

        % Real-time settings (optional): stop as soon as the constraint
        % violation drops below solver.stopViolation (1 cm / 1 cm/s for the
        % terminal and defect rows) and cap warm-started iterations. Closed
        % loop replanning corrects the remaining error; see config.landing.
        if isfield(planCfg, 'solver') && ~isempty(planCfg.solver)
            s = planCfg.solver;
            stopFcn = @(x, ov, state) strcmp(state, 'iter') && ov.iteration >= 1 ...
                                      && ov.constrviolation <= s.stopViolation;
            obj.opts = optimoptions(obj.opts, ...
                'ConstraintTolerance', s.constraintTol, ...
                'OptimalityTolerance', s.optimalityTol, ...
                'StepTolerance',       s.stepTol, ...
                'MaxIterations',       s.coldMaxIter, ...
                'OutputFcn',           stopFcn);
            obj.optsWarm = optimoptions(obj.opts, ...
                'MaxIterations',          s.warmMaxIter, ...
                'MaxFunctionEvaluations', s.warmMaxFunEvals);
        end
    end

    function setPath(obj, path)
        %SETPATH  Swap the UGV path (e.g. re-anchored every replanning cycle).
        obj.path = path;
    end

    function setTfMin(obj, tfMin)
        %SETTFMIN Lower bound on time-to-go for the next solves [s] (e.g. a
        %   final plan that must last at least the UGV braking time).
        obj.tfMin = tfMin;
    end

    %% ---------------------------------------------------------------
    function sol = solve(obj, x0, t0, guess)
        %SOLVE  One trajectory optimization from state x0 at time t0.
        n = obj.model.nDim;  ns = 2*n;

        % tf upper bound: UGV must still be on the path at t0+tf
        tfMax = obj.path.T - t0 - 1e-6;
        assert(tfMax > obj.tfMin, ...
            'TrajectoryOptimizer:pathEnd', ...
            'UGV reaches the path end before tfMin -- no rendezvous window.');
          % solveri bosa calistirmak yerine mintf kontrolu yapar ona gore
          % hata firlatir

        warm = nargin >= 4 && ~isempty(guess);
        if ~warm
            guess = planner.initialGuess(obj.model, obj.path, x0, t0, ...
                                         obj.N, obj.tfMin, tfMax);
        end
        % kac parametre verilmis onun kontrolu 
        guess.X(:,1) = x0;                      % guess must start at x0
        z0 = obj.pack(guess.X, guess.U, min(max(guess.tf, obj.tfMin), tfMax));

        % cold start warm starta gore bir tahmin yap sonra o tahminleri al 
       

        % ---- bounds -------------------------------------------------
        lb = -inf(obj.nz, 1);   ub = inf(obj.nz, 1);
        vIdx = obj.ixAll(n+1:end, :);           % all velocity entries
        lb(vIdx(:)) = -obj.model.vMax;  ub(vIdx(:)) = obj.model.vMax;
        lb(obj.iuAll(:)) = -obj.model.aMax;
        ub(obj.iuAll(:)) =  obj.model.aMax;
        if n == 3                               % climb/descent rate (z up)
            vzIdx = obj.ixAll(ns, :);
            lb(vzIdx) = max(lb(vzIdx), -obj.model.vzDownMax);
            ub(vzIdx) = min(ub(vzIdx),  obj.model.vzUpMax);
        end
        lb(obj.ixAll(:,1)) = x0;  ub(obj.ixAll(:,1)) = x0;   % fix x_0
        lb(obj.iTf) = obj.tfMin;  ub(obj.iTf) = tfMax;
        z0 = min(max(z0, lb), ub);              % project guess into box

        % ---- solve --------------------------------------------------
        if warm, opt = obj.optsWarm; else, opt = obj.opts; end
        tic;
        [zOpt, Jopt, exitflag, output] = fmincon( ...
            @(zz) obj.costFcn(zz), z0, [], [], [], [], lb, ub, ...
            @(zz) obj.nonlcon(zz, t0), opt);
        solveTime = toc;

        % ---- package ------------------------------------------------
        [X, U, tf] = obj.unpack(zOpt);
        tNodes = t0 + tf * (0:obj.N) / obj.N;

        sol = struct('t0', t0, 'tf', tf, 'tNodes', tNodes, ...
                     'X', X, 'U', U, 'z', zOpt, 'J', Jopt, ...
                     'exitflag', exitflag, 'iterations', output.iterations, ...
                     'solveTime', solveTime, ...
                     'pIntercept', obj.path.position(t0 + tf));
        sol.uFcn = @(t) uInterp(tNodes, U, t);

        % ---- diagnostics --------------------------------------------
        [c, ceq] = obj.nonlcon(zOpt, t0);
        sol.maxDefect   = max(abs(ceq(1:ns*obj.N)));
        sol.termPosErr  = norm(ceq(ns*obj.N + (1:n)));
        sol.termVelErr  = norm(ceq(ns*obj.N + n + (1:n)));
        sol.maxIneqViol = max(max(c), 0);

        if exitflag <= 0
            warning('TrajectoryOptimizer:noConvergence', ...
                'fmincon exitflag = %d -- solution may be unreliable.', exitflag);
        end
        obj.lastSol = sol;
    end

    %% ---------------------------------------------------------------
    function [J, g] = costFcn(obj, z)
        %COSTFCN  J = tf*(1 + w*E),  E = (h/2)*sum_k c_k ||u_k||^2.
        [~, U, tf] = obj.unpack(z);
        h  = 1 / obj.N;
        cw = 2 * ones(1, obj.N + 1);  cw([1 end]) = 1;   % trapezoid weights
        E  = (h/2) * sum(cw .* sum(U.^2, 1));
        J  = tf * (1 + obj.w * E);
        if nargout > 1
            g = zeros(obj.nz, 1);
            g(obj.iTf) = 1 + obj.w * E;
            gU = obj.w * tf * h * (cw .* U);             % nu x (N+1)
            g(obj.iuAll(:)) = gU(:);
        end
    end

    %% ---------------------------------------------------------------
    function [c, ceq, gc, gceq] = nonlcon(obj, z, t0)
        %NONLCON  Defects + terminal (ceq), norm limits (c), Jacobians.
        [X, U, tf] = obj.unpack(z);
        n = obj.model.nDim;  ns = 2*n;  N = obj.N;  h = 1/N;

        V = X(n+1:end, :);                 % n x (N+1)
        F = [V; U];                        % f(x_k,u_k) at every node

        % defects (ns x N), column k is d_{k-1}
        D = X(:,2:end) - X(:,1:end-1) ...
            - (h*tf/2) * (F(:,1:end-1) + F(:,2:end));

        % terminal
        tEnd = t0 + tf;
        pg = obj.path.position(tEnd);
        vg = obj.path.velocity(tEnd);
        ceq = [D(:);
               X(1:n, end) - pg;
               V(:, end)   - vg];

        % path inequalities -- NOTE: the speed constraint SKIPS node 0.
        % x_0 is pinned to the measured state; under disturbances the
        % measured speed can sit a hair above vMax, and constraining a
        % fixed variable makes the whole NLP infeasible (classic MPC
        % pitfall). Nodes 1..N must -- and easily can -- pull it back.
        c = [sum(V(:, 2:end).^2, 1)' - obj.model.vMax^2;
             sum(U.^2, 1)' - obj.model.aMax^2];

        if nargout > 2
            ag = obj.path.acceleration(tEnd);
            mEq = ns*N + ns;   mIn = N + (N+1);
            Jeq = zeros(mEq, obj.nz);
            Jc  = zeros(mIn, obj.nz);

            htf2 = h*tf/2;
            In   = eye(n);   Zn = zeros(n);
            Mk  = [-In, -htf2*In;  Zn, -In];   % d d_k / d x_k
            Mk1 = [ In, -htf2*In;  Zn,  In];   % d d_k / d x_{k+1}
            Bu  = [Zn; -htf2*In];              % d d_k / d u_k = d u_{k+1}

            for k = 1:N
                r = (k-1)*ns + (1:ns);
                Jeq(r, obj.ixAll(:,k))   = Mk;
                Jeq(r, obj.ixAll(:,k+1)) = Mk1;
                Jeq(r, obj.iuAll(:,k))   = Bu;
                Jeq(r, obj.iuAll(:,k+1)) = Bu;
                Jeq(r, obj.iTf) = -(h/2) * (F(:,k) + F(:,k+1));
            end

            % terminal rows
            idxN = obj.ixAll(:, end);
            rP = ns*N + (1:n);      rV = ns*N + n + (1:n);
            Jeq(rP, idxN(1:n))     = In;
            Jeq(rV, idxN(n+1:end)) = In;
            Jeq(rP, obj.iTf) = -vg;
            Jeq(rV, obj.iTf) = -ag;

            % inequality rows (speed rows start at node 1, not node 0)
            for k = 2:N+1
                ix = obj.ixAll(:,k);
                Jc(k-1, ix(n+1:end)) = 2*V(:,k)';
            end
            for k = 1:N+1
                Jc(N+k, obj.iuAll(:,k)) = 2*U(:,k)';
            end

            gc   = Jc';      % fmincon wants gradients as COLUMNS
            gceq = Jeq';
        end
    end

    %% ---------------------------------------------------------------
    function z = pack(obj, X, U, tf)
        z = [X(:); U(:); tf];
    end

    function [X, U, tf] = unpack(obj, z)
        n = obj.model.nDim;  ns = 2*n;  nu = n;  Np1 = obj.N + 1;
        X  = reshape(z(1:ns*Np1), ns, Np1);
        U  = reshape(z(ns*Np1 + (1:nu*Np1)), nu, Np1);
        tf = z(end);
    end
end
end

% ---- local helper --------------------------------------------------
function u = uInterp(tNodes, U, t)
%UINTERP  Piecewise-linear (first-order-hold) control interpolant.
%   t may be scalar or 1xK; returns nu x K. Clamped outside [t0, t0+tf].
t = min(max(t, tNodes(1)), tNodes(end));
u = interp1(tNodes', U', t(:), 'linear')';
end
