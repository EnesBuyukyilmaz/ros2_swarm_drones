    classdef UGVPath < handle
    %UGVPATH Arc-length parameterized waypoint path traversed at constant speed.
    %
    %   path = ugv.UGVPath(waypoints, V)
    %   path = ugv.UGVPath(waypoints, V, nGrid)
    %
    %   waypoints : nDim x m matrix (columns are waypoints, nDim = 2 or 3)
    %   V         : constant speed [m/s]
    %   nGrid     : arc-length refit resolution (default 2000)
    %
    %   Construction pipeline (Step 2 of the project):
    %     1) chord-length parameter: u_k = cumulative straight-line distance
    %     2) C^2 cubic spline gamma_tilde(u) through the waypoints
    %        (base MATLAB `spline`, vector-valued pp-form)
    %     3) numeric arc length s(u) = integral of |gamma_tilde'(u)| du
    %        on a dense grid (cumtrapz); inverse map u(s) by table lookup
    %     4) resample at (near-)uniform s knots -- waypoint arc lengths are
    %        kept as knots -- and refit a spline DIRECTLY in s. The result
    %        gamma(s) satisfies |gamma'(s)| ~= 1 by construction.
    %
    %   Constant-speed motion law:  s(t) = V * t   (the UGV is at the path
    %   start at t = 0; s is clamped to [0, L] outside the path).
    %
    %       position(t)       p_g(t) = gamma(s(t))
    %       velocity(t)       v_g(t) = V   * gamma'(s(t))   =>  |v_g| = V
    %       acceleration(t)   a_g(t) = V^2 * gamma''(s(t))  (centripetal)
    %       heading(t)        psi(t) = atan2(gamma'_y, gamma'_x)
    %       curvature(t)      kappa  = |gamma''(s)|
    %
    %   All queries are vectorized: t may be 1xK; outputs are nDim x K
    %   (heading/curvature: 1 x K). Requires only base MATLAB (R2017b+
    %   for vecnorm).
    
    properties (SetAccess = private)
        V           % constant speed [m/s]
        L           % total path length [m]
        T           % traversal duration L / V [s]
        nDim        % spatial dimension (2 or 3)
        waypoints   % original waypoints, nDim x m
        sWaypoints  % arc length at each waypoint, 1 x m
        tWaypoints  % arrival time at each waypoint, 1 x m
        pp          % pp-form of gamma(s)
        ddpp        % pp-form of gamma''(s)
        dpp         % pp-form of gamma'(s)
    end
    
    methods
        function obj = UGVPath(waypoints, V, nGrid)
            if nargin < 3, nGrid = 2000; end
            validateattributes(V, {'numeric'}, {'scalar','positive','finite'});
            [obj.nDim, m] = size(waypoints);
            assert(any(obj.nDim == [2 3]), 'waypoints must be 2xm or 3xm.');
            assert(m >= 2, 'need at least two waypoints.');
            obj.V = V;
            obj.waypoints = waypoints;
    
            % --- 1) chord-length parameter u --------------------------------
            du = vecnorm(diff(waypoints, 1, 2));
            assert(all(du > 0), 'consecutive waypoints must be distinct.');
            u = [0, cumsum(du)];
    
            % --- 2) C^2 spline through waypoints (parameter u, NOT arc length)
            ppU  = spline(u, waypoints);
            dppU = ppDer(ppU);
    
            % --- 3) numeric arc length s(u) and its inverse ------------------
            uu  = linspace(0, u(end), max(20*nGrid, 4e4));
            spd = vecnorm(ppval(dppU, uu));          % |gamma_tilde'(u)|
            ss  = cumtrapz(uu, spd);
            assert(all(diff(ss) > 0), ...
                'arc length must be strictly increasing (degenerate spline?).');
            obj.L = ss(end);
            obj.T = obj.L / V;
            obj.sWaypoints = interp1(uu, ss, u);
            obj.sWaypoints([1 end]) = [0, obj.L];    % exact endpoints
            obj.tWaypoints = obj.sWaypoints / V;
    
            % --- 4) refit directly in s (waypoint arc lengths as knots) ------
            sKnots = unique([linspace(0, obj.L, nGrid), obj.sWaypoints]);
            keep   = [true, diff(sKnots) > obj.L * 1e-9];  % drop hairline dups
            sKnots = sKnots(keep);
            sKnots(end) = obj.L;                     % protect the right end
            uKnots = interp1(ss, uu, sKnots);
            pts    = ppval(ppU, uKnots);
            obj.pp   = spline(sKnots, pts);          % gamma(s)
            obj.dpp  = ppDer(obj.pp);                % gamma'(s)
            obj.ddpp = ppDer(obj.dpp);               % gamma''(s)
        end
    
        function s = arcLengthAt(obj, t)
            %ARCLENGTHAT s(t) = V*t, clamped to the valid range [0, L].
            s = min(max(obj.V * t, 0), obj.L);
        end
    
        function p = position(obj, t)
            %POSITION p_g(t) = gamma(s(t)),  nDim x numel(t)
            p = ppval(obj.pp, obj.arcLengthAt(t));
        end
    
        function v = velocity(obj, t)
            %VELOCITY v_g(t) = V * gamma'(s(t)); |v_g| = V by construction.
            v = obj.V * ppval(obj.dpp, obj.arcLengthAt(t));
        end
    
        function a = acceleration(obj, t)
            %ACCELERATION a_g(t) = V^2 * gamma''(s(t)) -- purely centripetal.
            %   Needed by the optimizer: d v_g / d t = a_g enters the
            %   terminal-constraint Jacobian w.r.t. tf.
            a = obj.V^2 * ppval(obj.ddpp, obj.arcLengthAt(t));
        end
    
        function psi = heading(obj, t)
            %HEADING yaw angle of the tangent in the xy-plane [rad].
            d = ppval(obj.dpp, obj.arcLengthAt(t));
            psi = atan2(d(2,:), d(1,:));
        end
    
        function k = curvature(obj, t)
            %CURVATURE kappa(s(t)) = |gamma''(s)| under arc-length param.
            k = vecnorm(ppval(obj.ddpp, obj.arcLengthAt(t)));
        end
    
        function T = pathDuration(obj)
            T = obj.T;
        end
    end
    end
    
    % ---- local helper (base MATLAB replacement for fnder) -------------------
    function dpp = ppDer(pp)
    %PPDER Derivative of a (vector-valued) pp-form using unmkpp/mkpp only.
    %   Power rule applied row-wise to the local polynomial coefficients;
    %   works for any dimension d because differentiation is per-row.
    [breaks, coefs, ~, k, d] = unmkpp(pp);
    if k == 1
        dpp = mkpp(breaks, zeros(size(coefs, 1), 1), d);
    else
        dcoefs = coefs(:, 1:k-1) .* (k-1:-1:1);
        dpp = mkpp(breaks, dcoefs, d);
    end
    end
