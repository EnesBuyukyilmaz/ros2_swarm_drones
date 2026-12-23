function [path, why] = targetPath(loc, cfg, dt, V)
%TARGETPATH Bulusma hedefinin (pad'in targetHeight ustu) zamanla izledigi yol.
%
%   [path, why] = landing.targetPath(loc, cfg, dt, V)
%
%   loc : est.locateUgv ciktisi (tag aninda; yol AprilTag'e sabitlenmis)
%   dt  : tag aninda plan anina (drone durumunun damgasi) gecen sure [s]
%   V   : UGV hizi [m/s] (secili Nav2 controller'ina gore)
%
%   UGV sabit hizla yol boyunca gider: plan aninda s0 + V*dt'de. Donen
%   ugv.NavPath t = 0'da o noktadan baslar. Yol base_link'in izidir; pad
%   base_link'e gore sabit bir ofsette (8 cm onde) oldugundan, o anki
%   olculen ofset (pad - base_link) tum yola eklenir. z = olculen pad
%   yuksekligi + targetHeight.

path = [];  why = '';
P  = loc.path.P;  s = loc.path.s;
s0 = loc.s0 + V * dt;
kalan = loc.path.length - s0;
if kalan < cfg.landing.minRemaining && size(P, 2) >= 2
    % UGV yolun (rotanin) sonunda: yol son yonunde uzatilir. UGV duruyorsa V = minSpeed oldugundan hedef
    % neredeyse sabit; plan yine her dongude cozulur (UGV yeniden kalkarsa Nav2'nin yeni yolu gelir).
    d = P(1:2, end) - P(1:2, end - 1);
    if norm(d) < 1e-6, d = [1; 0]; end
    % en az ~20 s'lik yol: kisa uzatma (2 m) hedef UGV giderken tfMax'i ~2-3 s'ye indiriyor, 10+ m'lik
    % alcalma cozulemiyordu (her plan 'GEC KALDI')
    uz = cfg.landing.minRemaining - kalan + max(2.0, 20.0 * V);
    q = P(:, end);  q(1:2) = q(1:2) + d / norm(d) * uz;
    P = [P, q];  s = [s, s(end) + uz];
end

i   = find(s > s0, 1);
pts = [interp1(s', P', s0)', P(:, i:end)];
pts(1:2, :) = pts(1:2, :) + (loc.pad(1:2) - loc.ugv.p);
pts(3, :)   = loc.pad(3) + cfg.landing.targetHeight;
path = ugv.NavPath(pts, V);
end
