function [v, active] = cbfVelocity(p, vDes, others, t, P)
%CBFVELOCITY Bir drone'un kendi hiz komutunu carpismasiz yapan filtre (dagitik CBF).
%
%   [v, active] = formation.cbfVelocity(p, vDes, others, t, P)
%
%   p, vDes  bu drone'un konumu ve istenen hiz komutu [3x1]
%   others   yakindaki drone'larin mesajlari (p, v, stamp)
%   P        Ds (en kucuk mesafe), gamma, range, vMax
%
%   Her yakin drone j icin h = |p - pj|^2 - Ds^2 >= 0 olmali. Hiz komutu h'nin
%   birinci turevinde dogrudan gorundugu icin kural:
%       h' = 2 (p - pj)' (v - vj) >= -gamma h
%   j'nin hizi mesajindaki hiz kabul edilir; yani bu drone kacma isinin
%   tamamini ustlenir (lider hic kacmaz, takipciler hep kacar).
%   QP:  min |v - vDes|^2  ;  kurallar + her eksende |v| <= vMax
%   active = true: istenen hiz guvenlik icin degistirildi.

persistent opts
if isempty(opts)
    opts = optimoptions('quadprog', 'Display', 'off');
end
A = zeros(0, 3);  b = zeros(0, 1);
for k = 1:numel(others)
    a = t - others(k).stamp;
    pj = others(k).p + a * others(k).v;                         % bugune tasinmis
    dp = p - pj;
    if norm(dp) > P.range, continue; end
    h = dp' * dp - P.Ds^2;
    % 2 dp' v >= 2 dp' vj - gamma h   ->   -2 dp' v <= -2 dp' vj + gamma h
    A(end+1, :) = -2 * dp';                                     %#ok<AGROW>
    b(end+1, 1) = -2 * dp' * others(k).v + P.gamma * h;         %#ok<AGROW>
end
v = vDes;  active = false;
if isempty(A) || all(A * vDes <= b + 1e-9)
    return;                                                     % istenen komut zaten guvenli
end
lb = -P.vMax * ones(3, 1);  ub = -lb;
[vq, ~, flag] = quadprog(2 * eye(3), -2 * vDes, A, b, [], [], lb, ub, [], opts);
if flag > 0
    v = vq;  active = true;
else
    v = zeros(3, 1);  active = true;                            % cozum yok: dur
end
end
