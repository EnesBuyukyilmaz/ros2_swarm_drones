classdef Inbox < handle
%INBOX ROS 2 mesajlarini toplar (landing.runServer icin).
%
%   runServer her dongude abonelerin LatestMessage'ini on*() ile verir
%   (callback kullanilmaz: MATLAB cozum yaparken callback kuyrugu birikip
%   drone durumunu dondurabiliyordu). Ayni damgali mesaj tekrar islenmez.
%   Istisna: UGV yolu (onPlan) seyrek ve buyuk; callback ile, gelince bir kez.
%
%   Drone ve UGV durumlari son 'horizon' saniyelik bir tamponda tutulur;
%   boylece AprilTag olcumu hangi anda alindiysa drone'un O ANDAKI konumu
%   ve heading'i enterpole edilebilir (1-3 m/s'de 0.1-0.3 s'lik fark
%   onlarca cm demek). Zamanlar sim zamani [s] (header.stamp).

    properties
        horizon = 3.0        % tampon uzunlugu [s]
        tagFrame = 'landing_pad_link'   % hedef UGV'nin tag frame'i (AprilTag tag.frames)
        active  = false      % /landing/active
        tag     = []         % struct: t (3x1, optik), q (1x4 [w x y z]), stamp
        ref     = []         % struct: lat, lon, alt (PX4 EKF orijini)
        plan    = []         % 3 x K UGV yolu (map frame)
        planStamp = NaN
        planCount = 0        % farkli yol sayisi (yeni hedef = yeni yol)
        controller = ''      % UGV'nin Nav2 controller'i (FollowPath / FollowPathPrecise)
        D = zeros(0, 8)      % drone : [t x y z vx vy vz yaw]  (PX4 yerel ENU)
        G = zeros(0, 4)      % UGV   : [t x y yaw]             (map)
    end

    methods
        function obj = Inbox(horizon, tagFrame)
            if nargin >= 1, obj.horizon = horizon; end
            if nargin >= 2, obj.tagFrame = char(tagFrame); end
        end

        % ---- callback'ler ------------------------------------------------
        function onTf(obj, msg)
            if isempty(msg), return; end
            for k = 1:numel(msg.transforms)
                tr = msg.transforms(k);
                if strcmp(tr.child_frame_id, obj.tagFrame) && strcmp(tr.header.frame_id, 'camera_link')
                    t = tr.transform.translation;  q = tr.transform.rotation;
                    obj.tag = struct('t', [t.x; t.y; t.z], 'q', [q.w q.x q.y q.z], ...
                                     'stamp', landing.Inbox.stampOf(tr.header.stamp));
                end
            end
        end

        function onDrone(obj, msg)
            if isempty(msg), return; end
            p = msg.pose.pose.position;  v = msg.twist.twist.linear;
            row = [landing.Inbox.stampOf(msg.header.stamp), p.x, p.y, p.z, v.x, v.y, v.z, ...
                   landing.Inbox.yawOf(msg.pose.pose.orientation)];
            obj.D = landing.Inbox.push(obj.D, row, obj.horizon);
        end

        function onUgv(obj, msg)
            if isempty(msg), return; end
            p = msg.pose.pose.position;
            row = [landing.Inbox.stampOf(msg.header.stamp), p.x, p.y, ...
                   landing.Inbox.yawOf(msg.pose.pose.orientation)];
            obj.G = landing.Inbox.push(obj.G, row, obj.horizon);
        end

        function onRef(obj, msg)
            if isempty(msg), return; end
            obj.ref = struct('lat', msg.latitude, 'lon', msg.longitude, 'alt', msg.altitude);
        end

        function onPlan(obj, msg)
            if isempty(msg), return; end
            st = landing.Inbox.stampOf(msg.header.stamp);
            if st == obj.planStamp, return; end   % ayni yol: tekrar cozme
            obj.planCount = obj.planCount + 1;
            n = numel(msg.poses);
            P = zeros(3, n);
            for k = 1:n
                q = msg.poses(k).pose.position;
                P(:, k) = [q.x; q.y; q.z];
            end
            obj.plan = P;
            obj.planStamp = landing.Inbox.stampOf(msg.header.stamp);
        end

        function onActive(obj, msg)
            if isempty(msg), return; end
            obj.active = logical(msg.data);
        end

        function onController(obj, msg)
            if isempty(msg), return; end
            obj.controller = char(msg.data);
        end

        % ---- sorgular ----------------------------------------------------------
        function d = latestDrone(obj)
            d = [];
            if isempty(obj.D), return; end
            d = landing.Inbox.unpackDrone(obj.D(end, :));
        end

        function d = droneAt(obj, t)
            %DRONEAT Drone durumu t aninda (tampon disindaysa bos).
            d = [];
            row = landing.Inbox.interpRow(obj.D, t, 8);
            if ~isempty(row), d = landing.Inbox.unpackDrone(row); end
        end

        function [v, dirYaw] = ugvSpeed(obj, window)
            %UGVSPEED Son 'window' saniyedeki yatay yer degistirmeden UGV hizi [m/s]
            %   ve hareket yonu [rad, map ENU]. Yerinde donerken ya da dururken
            %   ~0; geri giderken de pozitif (yon o zaman arkayi gosterir).
            v = NaN;  dirYaw = NaN;
            if size(obj.G, 1) < 2, return; end
            B = obj.G(obj.G(:, 1) >= obj.G(end, 1) - window, :);
            if size(B, 1) < 2 || B(end, 1) - B(1, 1) < 0.5 * window, return; end
            dp = B(end, 2:3) - B(1, 2:3);
            v = norm(dp) / (B(end, 1) - B(1, 1));
            dirYaw = atan2(dp(2), dp(1));
        end

        function u = ugvAt(obj, t)
            u = [];
            row = landing.Inbox.interpRow(obj.G, t, 4);
            if ~isempty(row), u = struct('p', row(2:3)', 'yaw', row(4)); end
        end
    end

    methods (Static)
        function s = stampOf(st)
            s = double(st.sec) + double(st.nanosec) * 1e-9;
        end

        function y = yawOf(q)
            y = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y^2 + q.z^2));
        end
    end

    methods (Static, Access = private)
        function B = push(B, row, horizon)
            if ~isempty(B) && row(1) <= B(end, 1)
                return;                           % ayni/eski damga: atla
            end
            B = [B; row];
            B = B(B(:, 1) >= row(1) - horizon, :);
        end

        function row = interpRow(B, t, yawCol)
            % Damgalar arasinda dogrusal; son ornekten en fazla 0.15 s ileri
            % uzatma (tag damgasi drone'un son orneginden biraz yeni olabilir).
            row = [];
            if size(B, 1) < 2 || t < B(1, 1) || t > B(end, 1) + 0.15, return; end
            Bu = B;  Bu(:, yawCol) = unwrap(B(:, yawCol));
            row = interp1(Bu(:, 1), Bu, min(t, Bu(end, 1)), 'linear');
            if t > Bu(end, 1)                     % kisa ileri uzatma (sabit hiz)
                dt = t - Bu(end, 1);
                if yawCol == 8, row(2:4) = row(2:4) + dt * row(5:7); end
                row(1) = t;
            end
            row(yawCol) = angle(exp(1i * row(yawCol)));
        end

        function d = unpackDrone(row)
            d = struct('t', row(1), 'p', row(2:4)', 'v', row(5:7)', 'yaw', row(8));
        end
    end
end
