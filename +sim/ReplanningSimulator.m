classdef ReplanningSimulator < handle
%REPLANNINGSIMULATOR  Closed-loop MPC-style rendezvous simulation (Step 6).
%
%   rsim = sim.ReplanningSimulator(model, path, optimizer, cfg)
%   log  = rsim.run(x0, t0)
%
%   Two clocks:
%     dtSim    (cfg.plan.dtSim)    -- plant integration step (RK4)
%     dtReplan (cfg.plan.dtReplan) -- optimization refresh period
%
%   Loop policy:
%     warm start : previous solution time-shifted to 'now' (shiftGuess)
%     fallback   : if fmincon fails (exitflag <= 0 or throws), keep
%                  flying the previous plan -- it is still feasible
%     terminal   : when 0 < t_go <= cfg.sim.terminalHold, freeze the
%                  plan and ride it out open loop
%     rescue     : if the plan expires (t_go <= 0) without touchdown,
%                  replanning resumes at the normal cadence
%     abort      : after 50 rejected solves the run stops with a clear
%                  message instead of burning wall-clock time
%
%   Progress: one status line per simulated second (disable with
%   cfg.sim.verbose = false).
%
%   Disturbance: cfg.sim.disturbance = @(t,x) extra acceleration, added
%   to the commanded u INSIDE THE PLANT ONLY. The planner never sees it.
%
%   Returns a self-contained log struct consumed by the Step 7 viz.

properties (SetAccess = private)
    model        % uav.UAVModel
    path         % ugv.UGVPath
    opt          % planner.TrajectoryOptimizer
    cfg          % full config struct (stored into the log)
    dtSim
    dtReplan
    posTol
    velTol
    terminalHold
    tMax
    distFcn
end

methods
    function obj = ReplanningSimulator(model, path, optimizer, cfg)
        obj.model        = model;
        obj.path         = path;
        obj.opt          = optimizer;
        obj.cfg          = cfg;
        obj.dtSim        = cfg.plan.dtSim;
        obj.dtReplan     = cfg.plan.dtReplan;
        obj.posTol       = cfg.sim.posTol;
        obj.velTol       = cfg.sim.velTol;
        obj.terminalHold = cfg.sim.terminalHold;
        obj.tMax         = cfg.sim.tMax;
        obj.distFcn      = cfg.sim.disturbance;
    end

    function log = run(obj, x0, t0)
        n = obj.model.nDim;
        verbose = ~isfield(obj.cfg.sim, 'verbose') || obj.cfg.sim.verbose;
        printEvery = max(round(1 / obj.dtSim), 1);      % ~1 sim-second

        % ---- preallocation ---------------------------------------------
        Kmax = ceil((obj.tMax - t0) / obj.dtSim) + 2;
        Rmax = ceil((obj.tMax - t0) / obj.dtReplan) + 2;
        log = struct();
        log.cfg = obj.cfg;
        log.t = zeros(1, Kmax);
        log.X = zeros(2*n, Kmax);
        log.U = zeros(n, Kmax);          % applied over [t_i, t_{i+1})
        log.D = zeros(n, Kmax);
        rp = struct('t', zeros(1, Rmax), 'tf', zeros(1, Rmax), ...
                    'exitflag', zeros(1, Rmax), 'iters', zeros(1, Rmax), ...
                    'solveTime', zeros(1, Rmax), 'accepted', false(1, Rmax));
        plans = cell(1, Rmax);

        % ---- cold-start solve --------------------------------------------
        t = t0;   x = x0;   k = 1;
        log.t(1) = t;   log.X(:,1) = x;

        if verbose, fprintf('cold-start solve...\n'); end
        sol = obj.opt.solve(x, t);
        if verbose
            fprintf('  tf = %.2f s (exitflag %d, %.0f ms)\n', ...
                    sol.tf, sol.exitflag, sol.solveTime*1000);
        end
        j = 1;
        rp.t(1)         = t;
        rp.tf(1)        = sol.tf;
        rp.exitflag(1)  = sol.exitflag;
        rp.iters(1)     = sol.iterations;
        rp.solveTime(1) = sol.solveTime;
        rp.accepted(1)  = sol.exitflag > 0;
        plans{1} = struct('tNodes', sol.tNodes, 'P', obj.model.getPos(sol.X));

        tNextReplan = t + obj.dtReplan;
        landed = false;   nFail = 0;

        % ---- main loop ----------------------------------------------------
        while t < obj.tMax
            tGo = (sol.t0 + sol.tf) - t;

            timeForReplan = t >= tNextReplan - 1e-9;
            holdOff = (tGo <= obj.terminalHold) && (tGo > 0);  % terminal glide

            if timeForReplan && ~holdOff
                guess = obj.shiftGuess(sol, t);
                cand = [];
                try
                    cand = obj.opt.solve(x, t, guess);
                catch
                    % e.g. UGV about to run out of path -- keep old plan
                end
                ok = ~isempty(cand) && cand.exitflag > 0;
                if ok
                    sol = cand;
                else
                    nFail = nFail + 1;
                    if nFail >= 50
                        warning('ReplanningSimulator:abort', ...
                            ['fmincon rejected %d times -- aborting. ', ...
                             'Verify the FIXED TrajectoryOptimizer is on ', ...
                             'the path:  which planner.TrajectoryOptimizer -all'], nFail);
                        break;
                    end
                end

                j = j + 1;
                rp.t(j)  = t;
                rp.tf(j) = (sol.t0 + sol.tf) - t;   % active plan's t_go
                if ~isempty(cand)
                    rp.exitflag(j)  = cand.exitflag;
                    rp.iters(j)     = cand.iterations;
                    rp.solveTime(j) = cand.solveTime;
                else
                    rp.exitflag(j)  = -99;          % solver threw
                end
                rp.accepted(j) = ok;
                plans{j} = struct('tNodes', sol.tNodes, ...
                                  'P', obj.model.getPos(sol.X));

                tNextReplan = t + obj.dtReplan;
            end

            % ---- one plant step (control + unknown disturbance) ----------
            u = sol.uFcn(t);
            d = obj.distFcn(t, x);
            x = obj.model.stepRK4(x, u + d, obj.dtSim);
            log.U(:,k) = u;
            log.D(:,k) = d;
            t = t + obj.dtSim;
            k = k + 1;
            log.t(k) = t;
            log.X(:,k) = x;

            % ---- status + touchdown test vs. the TRUE UGV state ----------
            pErr = norm(obj.model.getPos(x) - obj.path.position(t));
            vErr = norm(obj.model.getVel(x) - obj.path.velocity(t));

            if verbose && mod(k, printEvery) == 0
                fprintf('  t = %5.2f s | dist = %6.2f m | t_go = %5.2f s | replans %3d (fail %d)\n', ...
                        t, pErr, max(tGo, 0), j, nFail);
            end

            if pErr < obj.posTol && vErr < obj.velTol
                landed = true;
                break;
            end
            if t > obj.path.T
                break;                    % UGV finished the path -- missed
            end
        end

        % ---- trim + summary ------------------------------------------------
        log.t = log.t(1:k);
        log.X = log.X(:, 1:k);
        log.U = log.U(:, 1:max(k-1, 1));
        log.D = log.D(:, 1:max(k-1, 1));
        log.rp = structfun(@(f) f(1:j), rp, 'UniformOutput', false);
        log.plans = plans(1:j);
        log.landed      = landed;
        log.tEnd        = t;
        log.finalPosErr = norm(obj.model.getPos(x) - obj.path.position(t));
        log.finalVelErr = norm(obj.model.getVel(x) - obj.path.velocity(t));
        log.nFail       = nFail;
    end
end

methods (Access = private)
    function guess = shiftGuess(obj, sol, tNow)
        %SHIFTGUESS  Time-shift the previous solution as a warm start.
        N = obj.opt.N;
        tfNew = max((sol.t0 + sol.tf) - tNow, obj.opt.tfMin);
        tq  = tNow + tfNew * (0:N) / N;
        tqC = min(max(tq, sol.tNodes(1)), sol.tNodes(end));
        Xg = interp1(sol.tNodes', sol.X', tqC(:), 'linear')';
        Ug = interp1(sol.tNodes', sol.U', tqC(:), 'linear')';
        guess = struct('X', Xg, 'U', Ug, 'tf', tfNew);
    end
end
end
