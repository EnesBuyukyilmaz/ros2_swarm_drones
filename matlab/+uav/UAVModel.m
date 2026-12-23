classdef UAVModel < handle
%UAVMODEL  Point-mass UAV with double-integrator translational dynamics.
%
%   model = uav.UAVModel(nDim, vMax, aMax)
%   model = uav.UAVModel(nDim, vMax, aMax, vzUpMax, vzDownMax)
%
%   State   x = [p; v]   (2*nDim x 1)
%   Control u             (nDim x 1, net acceleration incl. gravity)
%   Dynamics:  dp/dt = v,  dv/dt = u
%
%   Constraints (enforced by the planner, checked here for diagnostics):
%       ||v|| <= vMax
%       ||u|| <= aMax
%       -vzDownMax <= v_z <= vzUpMax   (nDim = 3, z up; default: inf)
%
%   Key methods:
%       f(x, u)              -- state derivative dx/dt
%       stepRK4(x, u, dt)    -- single fixed-step RK4 integration
%       simulate(x0, uFcn, tSpan, dt)  -- multi-step RK4 trajectory
%       simulateODE45(x0, uFcn, tSpan) -- ode45 reference trajectory
%
%   The dynamics function f(x,u) is stored as a replaceable function
%   handle obj.dynFcn, so swapping in a nonlinear quadrotor model
%   later requires changing only that handle -- no planner rewrites.

properties (SetAccess = private)
    nDim    % spatial dimension (2 or 3)
    vMax    % maximum speed [m/s]
    aMax    % maximum acceleration [m/s^2]
    vzUpMax    % maximum climb rate [m/s] (nDim = 3)
    vzDownMax  % maximum descent rate [m/s], positive number (nDim = 3)
    dynFcn  % function handle @(x,u) -> dx/dt, replaceable
end

methods
    function obj = UAVModel(nDim, vMax, aMax, vzUpMax, vzDownMax)
        validateattributes(nDim, {'numeric'}, {'scalar','integer','>=',2,'<=',3});
        if nargin < 4, vzUpMax = inf; end
        if nargin < 5, vzDownMax = inf; end
        validateattributes(vzUpMax,   {'numeric'}, {'scalar','positive'});
        validateattributes(vzDownMax, {'numeric'}, {'scalar','positive'});
        obj.nDim = nDim;
        obj.vMax = vMax;
        obj.aMax = aMax;
        obj.vzUpMax   = vzUpMax;
        obj.vzDownMax = vzDownMax;
        obj.dynFcn = @(x, u) obj.defaultDynamics(x, u);
    end

    %% --- dynamics -------------------------------------------------------
    function dxdt = f(obj, x, u)
        %F  State derivative: dx/dt = f(x, u).
        %   x : (2*nDim) x K     u : nDim x K
        %   Returns (2*nDim) x K
        dxdt = obj.dynFcn(x, u);
    end

    %% --- single RK4 step ------------------------------------------------
    function xNext = stepRK4(obj, x, u, dt)
        %STEPRK4  One fixed-step 4th-order Runge-Kutta integration.
        %   Control u is held constant over the step (zero-order hold).
        k1 = obj.f(x,            u);
        k2 = obj.f(x + dt/2*k1,  u);
        k3 = obj.f(x + dt/2*k2,  u);
        k4 = obj.f(x + dt*k3,    u);
        xNext = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);
    end

    %% --- multi-step RK4 simulation -------------------------------------
    function [tVec, X] = simulate(obj, x0, uFcn, tSpan, dt)
        %SIMULATE  Integrate forward with RK4 at fixed step dt.
        %   x0   : (2*nDim) x 1 initial state
        %   uFcn : @(t, x) -> nDim x 1 control law
        %   tSpan: [t0 tf]
        %   dt   : integration step size [s]
        %
        %   Returns:
        %     tVec : 1 x K time stamps
        %     X    : (2*nDim) x K state history (columns)
        t0 = tSpan(1);  tf = tSpan(2);
        tVec = t0 : dt : tf;
        if tVec(end) < tf          % include the final time
            tVec(end+1) = tf;
        end
        K = numel(tVec);
        X = zeros(2*obj.nDim, K);
        X(:,1) = x0;
        for i = 1:K-1
            h = tVec(i+1) - tVec(i);
            u = uFcn(tVec(i), X(:,i));
            X(:,i+1) = obj.stepRK4(X(:,i), u, h);
        end
    end

    %% --- ode45 reference simulation ------------------------------------
    function [tVec, X] = simulateODE45(obj, x0, uFcn, tSpan)
        %SIMULATEODE45  Integrate with MATLAB's ode45 for cross-validation.
        %   Same interface as simulate but uses adaptive stepping.
        opts = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
        odefun = @(t, x) obj.f(x, uFcn(t, x));
        [tVec, Xmat] = ode45(odefun, tSpan, x0, opts);
        tVec = tVec';
        X    = Xmat';        % -> (2*nDim) x K
    end

    %% --- constraint checking (diagnostic, not enforcement) --------------
    function [vViol, uViol, vzViol] = checkLimits(obj, X, U)
        %CHECKLIMITS  Return max constraint violations (0 = feasible).
        %   X : (2*nDim) x K state trajectory
        %   U : nDim x K control history
        %   vzViol : worst climb/descent rate excess (0 for nDim = 2)
        speeds = vecnorm(X(obj.nDim+1:end, :));
        accels = vecnorm(U);
        vViol  = max(max(speeds - obj.vMax), 0);
        uViol  = max(max(accels - obj.aMax), 0);
        vzViol = 0;
        if obj.nDim == 3
            vz = X(end, :);
            vzViol = max([vz - obj.vzUpMax, -vz - obj.vzDownMax, 0]);
        end
    end

    %% --- state extraction helpers ---------------------------------------
    function p = getPos(obj, x)
        p = x(1:obj.nDim, :);
    end
    function v = getVel(obj, x)
        v = x(obj.nDim+1:end, :);
    end
    function n = stateSize(obj)
        n = 2 * obj.nDim;
    end
end

methods (Access = private)
    function dxdt = defaultDynamics(obj, x, u)
        %DEFAULTDYNAMICS  Double integrator: dp/dt = v, dv/dt = u.
        n = obj.nDim;
        dxdt = [x(n+1:end, :);   % dp/dt = v
                u];               % dv/dt = u
    end
end
end
