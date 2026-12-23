classdef NavPath < handle
%NAVPATH Nav2 yolundan parcali dogrusal (spline'siz), sabit hizli UGV yolu.
%
%   path = ugv.NavPath(P, V)
%   path = ugv.NavPath(P, V, tangentWindow)
%
%   P : 3 x K (ya da 2 x K) yol noktalari [m]; noktalar yolun kendisidir,
%       aralarinda dogrusal enterpolasyon yapilir. Ardisik cakisik noktalar
%       atilir, baska hicbir nokta degistirilmez.
%   V : sabit hiz [m/s]; t = 0'da UGV yolun ilk noktasinda.
%
%   ugv.UGVPath ile ayni arayuz (TrajectoryOptimizer, initialGuess, viz
%   degismeden calisir): position(t), velocity(t), acceleration(t),
%   heading(t), curvature(t), arcLengthAt(t), pathDuration(), T, L, V.
%
%   Hiz yonu: NavFn yolu 0.1 m'lik izgara kiriklari icerir; tek segmentin
%   yonu titrer ve optimizer'in terminal hiz hedefini ziplatir. Bu yuzden
%   yon, s'nin +-tangentWindow (varsayilan 0.5 m) etrafindaki kiristen
%   alinir. Konumlar etkilenmez. Ivme 0 kabul edilir (duz segmentler).

    properties (SetAccess = private)
        V           % sabit hiz [m/s]
        L           % yol uzunlugu [m]
        T           % L / V [s]
        nDim        % 2 ya da 3
        waypoints   % nDim x K (cakisiklar atilmis)
        sWaypoints  % 1 x K yay uzunlugu
        tWaypoints  % 1 x K varis zamani
        tangents    % nDim x K birim yon (pencereli)
    end

    methods
        function obj = NavPath(P, V, tangentWindow)
            if nargin < 3, tangentWindow = 0.5; end
            validateattributes(V, {'numeric'}, {'scalar', 'positive', 'finite'});
            keep = [true, vecnorm(diff(P, 1, 2)) > 1e-9];
            P = P(:, keep);
            assert(size(P, 2) >= 2, 'NavPath:tooShort', 'En az iki ayrik nokta gerekli.');

            obj.nDim = size(P, 1);
            obj.V = V;
            obj.waypoints = P;
            obj.sWaypoints = [0, cumsum(vecnorm(diff(P, 1, 2)))];
            obj.L = obj.sWaypoints(end);
            obj.T = obj.L / V;
            obj.tWaypoints = obj.sWaypoints / V;

            sA = max(obj.sWaypoints - tangentWindow, 0);
            sB = min(obj.sWaypoints + tangentWindow, obj.L);
            d  = obj.pointAt(sB) - obj.pointAt(sA);
            obj.tangents = d ./ max(vecnorm(d), eps);
        end

        function s = arcLengthAt(obj, t)
            s = min(max(obj.V * t, 0), obj.L);
        end

        function p = position(obj, t)
            p = obj.pointAt(obj.arcLengthAt(t));
        end

        function v = velocity(obj, t)
            s  = obj.arcLengthAt(t);
            tg = interp1(obj.sWaypoints', obj.tangents', s(:), 'linear')';
            v  = obj.V * tg ./ max(vecnorm(tg), eps);
        end

        function a = acceleration(obj, t)
            a = zeros(obj.nDim, numel(t));
        end

        function psi = heading(obj, t)
            v = obj.velocity(t);
            psi = atan2(v(2, :), v(1, :));
        end

        function k = curvature(obj, t)
            k = zeros(1, numel(t));
        end

        function T = pathDuration(obj)
            T = obj.T;
        end
    end

    methods (Access = private)
        function p = pointAt(obj, s)
            p = interp1(obj.sWaypoints', obj.waypoints', s(:), 'linear')';
        end
    end
end
