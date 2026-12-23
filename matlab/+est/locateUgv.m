function loc = locateUgv(snap, estCfg)
%LOCATEUGV UGV'yi ve yolunu drone'un yerel frame'inde konumlandirir.
%
%   loc = est.locateUgv(snap, cfg.est)
%
%   Cikti frame'i: drone'un YEREL ENU frame'i (x dogu, y kuzey, z yukari),
%   orijin = PX4 vehicle_local_position ref_lat/ref_lon (EKF orijini).
%   PX4 NED -> bu frame: (x, y, z) = (E, N, -D).
%
%   Adimlar
%     1) map -> yerel: map orijini datum'da, yerel orijin PX4 ref'te;
%        aradaki fark ref_lat/lon'un datum'a gore yeri.
%     2) Tag gorunuyorsa: drone konumu + est.tagToNed -> pad; pad'den UGV
%        base_link'e UGV'nin IMU yaw'i ile gecilir.
%     3) Kayma d = (tag'den UGV) - (UGV'nin kendi GPS/EKF konumu). Yol d
%        kadar kaydirilir: yol drone'un gordugu yere oturur, iki GPS'in
%        hatasi devre disi kalir. Tag yoksa d = 0 (UGV'nin kendi konumu).
%     4) UGV'nin yol uzerindeki yeri: en yakin segment -> s0 (yolun
%        basindan mesafe), yanal sapma, o noktadaki yol yonu.

% ---- 1) map -> drone yerel ENU -------------------------------------------
d  = snap.drone;
[offE, offN] = est.llToEnu(d.ref.lat, d.ref.lon, estCfg.datumLat, estCfg.datumLon);
off = [offE; offN];                                   % PX4 orijininin map'teki yeri

loc.mapToLocal = -off;
loc.drone.p    = [d.ned(2); d.ned(1); -d.ned(3)];
loc.drone.headingNed = d.heading;
loc.drone.yaw  = wrapPi(pi/2 - d.heading);          % ENU yaw (doguya gore, CCW)

loc.ugvSelf.p   = snap.ugv_self.xy(:) - off;
loc.ugvSelf.yaw = snap.ugv_self.yaw;                  % map ENU = yerel ENU eksenleri

% ---- 2) AprilTag -> pad -> UGV base_link ---------------------------------
loc.tagVisible = isfield(snap, 'tag') && snap.tag.visible;
yawImu = loc.ugvSelf.yaw;
loc.ugvYawTag = NaN;
if loc.tagVisible
    [relNed, yawTagNed] = est.tagToNed(snap.tag.t_opt, snap.tag.q_opt, d.heading, estCfg.camMount);
    loc.relNed = relNed;
    loc.pad    = loc.drone.p + [relNed(2); relNed(1); -relNed(3)];
    loc.ugvYawTag = wrapPi(pi/2 - yawTagNed - estCfg.tagYawOffset);
    c = cos(yawImu); s = sin(yawImu);
    loc.ugv.p = loc.pad(1:2) - [c -s; s c] * estCfg.padOffset(1:2);
    loc.ugv.source = 'apriltag';
    loc.offset = loc.ugv.p - loc.ugvSelf.p;
else
    loc.ugv.p = loc.ugvSelf.p;
    loc.ugv.source = 'ugv_gps';
    loc.offset = [0; 0];
end
loc.ugv.yaw = yawImu;

% ---- 3) yol: map -> yerel, AprilTag'e sabitle ----------------------------
Pmap = snap.plan.P;
loc.path.Pgps = [Pmap(1:2, :) - off; Pmap(3, :)];
loc.path.P    = [loc.path.Pgps(1:2, :) + loc.offset; loc.path.Pgps(3, :)];
loc.path.s    = [0, cumsum(vecnorm(diff(loc.path.P(1:2, :), 1, 2)))];
loc.path.length = loc.path.s(end);

% ---- 4) UGV yolun neresinde ------------------------------------------------
[loc.s0, loc.lateral, loc.idx0] = projectOnPath(loc.path.P(1:2, :), loc.path.s, loc.ugv.p);
loc.remaining = loc.path.length - loc.s0;
% Yol yonu: tek 0.1 m'lik NavFn segmenti izgara kirikligiyla gurultulu;
% s0'dan 1 m ilerideki noktaya dogru olan yon kullanilir.
iAhead = find(loc.path.s >= loc.s0 + 1.0, 1);
if isempty(iAhead), iAhead = size(loc.path.P, 2); end
dv = loc.path.P(1:2, iAhead) - loc.path.P(1:2, loc.idx0);
loc.pathYaw = atan2(dv(2), dv(1));

% ---- hiz modu ----------------------------------------------------------------
loc.controller = snap.ugv_mode.controller;
loc.landing    = snap.ugv_mode.landing;
loc.speed      = snap.ugv_mode.speed;

% ---- simulasyon dogrulamasi (Gazebo world = map) --------------------------------
loc.truth = [];
if isfield(snap, 'truth') && ~isempty(snap.truth)
    t = snap.truth;
    loc.truth.drone = t.drone.xyz(:) - [off; 0];
    loc.truth.ugv   = t.ugv.xyz(1:2) - off;
    loc.truth.ugvYaw = t.ugv.yaw;
    if isfield(t, 'pad'), loc.truth.pad = t.pad(:) - [off; 0]; end
end
end

function [s0, lateral, idx] = projectOnPath(P, s, q)
% q noktasinin P yoluna en yakin noktasi: yol boyunca mesafe ve isaretli
% yanal sapma (+ sol). Yol sirasi = gidis yonu (bastan hedefe).
A = P(:, 1:end-1);  B = P(:, 2:end);  AB = B - A;
L2 = max(sum(AB.^2, 1), eps);
u  = min(max(sum((q - A) .* AB, 1) ./ L2, 0), 1);
C  = A + AB .* u;
[dist, idx] = min(vecnorm(C - q));
s0  = s(idx) + u(idx) * sqrt(L2(idx));
side = sign(AB(1, idx) * (q(2) - A(2, idx)) - AB(2, idx) * (q(1) - A(1, idx)));
lateral = side * dist;
end

function a = wrapPi(a)
% Aciyi [-pi, pi] araligina sarar (wrapToPi Mapping Toolbox ister).
a = angle(exp(1i * a));
end
