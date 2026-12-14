classdef BrakingPath < handle
%BRAKINGPATH Sabit yavaslamayla duran UGV: ugv.NavPath geometrisi, frenleyen hiz.
%
%   path = ugv.BrakingPath(navPath, v0, a)
%
%   navPath : ugv.NavPath (t = 0'da baslangic noktasinda; geometri ondan)
%   v0      : t = 0'daki hiz [m/s]
%   a       : yavaslama [m/s^2] (> 0)
%
%   Yol boyu s(t) = v0 t - a t^2 / 2 (t <= Tb = v0 / a), sonra s = D = v0^2 / (2a)
%   ve UGV durur. Optimizer'in terminal kosulu (konum + hiz eslesmesi)
%   t >= Tb icin durmus hedefe esitlenir: son planin terminal hizi 0, bitis
%   noktasi durma noktasi olur. Arayuz ugv.NavPath ile ayni.

    properties (SetAccess = private)
        base        % ugv.NavPath (sabit hizli, geometri)
        v0          % baslangic hizi [m/s]
        a           % yavaslama [m/s^2]
        Tb          % durma suresi [s]
        D           % durma mesafesi [m]
        V           % = v0 (arayuz)
        L           % yol uzunlugu [m]
        T           % optimizer ufku: durduktan sonra da hedef gecerli [s]
    end

    methods
        function obj = BrakingPath(navPath, v0, a)
            validateattributes(a, {'numeric'}, {'scalar', 'positive', 'finite'});
            obj.base = navPath;
            obj.v0 = max(v0, 0);
            obj.a  = a;
            obj.Tb = obj.v0 / a;
            obj.D  = min(obj.v0^2 / (2 * a), navPath.L);
            obj.V  = obj.v0;
            obj.L  = navPath.L;
            obj.T  = obj.Tb + 60;
        end

        function s = arcLengthAt(obj, t)
            t = min(max(t, 0), obj.Tb);
            s = min(obj.v0 * t - obj.a * t.^2 / 2, obj.D);
        end

        function sd = speedAt(obj, t)
            sd = max(obj.v0 - obj.a * max(t, 0), 0);
            sd(obj.arcLengthAt(t) >= obj.L) = 0;
        end

        function p = position(obj, t)
            p = obj.base.position(obj.arcLengthAt(t) / obj.base.V);
        end

        function v = velocity(obj, t)
            v = obj.unitTangent(t) .* obj.speedAt(t);
        end

        function acc = acceleration(obj, t)
            braking = obj.speedAt(t) > 0;                % yay egriligi ihmal
            acc = obj.unitTangent(t) .* (-obj.a * braking);
        end

        function psi = heading(obj, t)
            u = obj.unitTangent(t);
            psi = atan2(u(2, :), u(1, :));
        end

        function k = curvature(~, t)
            k = zeros(1, numel(t));
        end

        function T = pathDuration(obj)
            T = obj.T;
        end
    end

    methods (Access = private)
        function u = unitTangent(obj, t)
            vb = obj.base.velocity(obj.arcLengthAt(t) / obj.base.V);
            u  = vb ./ max(vecnorm(vb), eps);
        end
    end
end
