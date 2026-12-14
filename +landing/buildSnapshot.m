function [snap, tTag, why] = buildSnapshot(inbox, cfg, tState, V)
%BUILDSNAPSHOT est.locateUgv'nin girdisini canli verilerden kurar.
%
%   [snap, tTag, why] = landing.buildSnapshot(inbox, cfg, tState, V)
%
%   Tag olcum ani tTag referans alinir: drone konumu/heading'i ve UGV'nin
%   kendi konumu o ana enterpole edilir. Veri eksikse ya da tag
%   cfg.landing.tagMaxAge'den eskiyse snap bos doner, 'why' nedeni verir
%   (bu durumda yeni plan uretilmez).

snap = [];  tTag = NaN;  why = '';
if isempty(inbox.tag),  why = 'tag hic gorulmedi';  return; end
tTag = inbox.tag.stamp;
age = tState - tTag;
if age > cfg.landing.tagMaxAge, why = sprintf('tag gorunmuyor (%.2f s eski)', age);  return; end
if isempty(inbox.ref),  why = 'PX4 ref (/landing/px4_ref) yok';  return; end

d = inbox.droneAt(tTag);
if isempty(d), why = 'drone durumu tag anina enterpole edilemedi';  return; end
u = inbox.ugvAt(tTag);
if isempty(u), why = 'UGV odometrisi tag anina enterpole edilemedi';  return; end
P = inbox.plan;
if isempty(P)
    % UGV'nin Nav2 yolu yok (hic hedef almamis, duruyor): UGV'nin konumundan yonunde kisa duz yol. Duran
    % UGV'de hedef neredeyse sabit kalir (V = minSpeed); UGV hedef alinca Nav2 yolu gelir ve o kullanilir.
    P = [u.p(1:2), u.p(1:2) + 5.0 * [cos(u.yaw); sin(u.yaw)]];
    P(3, :) = 0;
end

snap.drone = struct('ned', [d.p(2); d.p(1); -d.p(3)], ...     % ENU -> NED
                    'heading', pi/2 - d.yaw, ...               % ENU yaw -> NED heading
                    'ref', inbox.ref);
snap.tag = struct('visible', true, 't_opt', inbox.tag.t, 'q_opt', inbox.tag.q);
snap.ugv_self = struct('xy', u.p, 'yaw', u.yaw);
snap.ugv_mode = struct('controller', inbox.controller, 'speed', V, 'landing', true);
snap.plan.P = P;
snap.truth = [];
end
