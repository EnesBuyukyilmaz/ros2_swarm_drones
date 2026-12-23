function P = waypointPath(W, R, ds)
%WAYPOINTPATH Waypoint'lerden, koseleri R yaricapli yaylarla yuvarlatilmis rota.
%
%   P = formation.waypointPath(W, R)        % W: 2 x M waypoint [m]
%   P = formation.waypointPath(W, R, ds)    % ds: nokta araligi [m] (varsayilan 0.25)
%
%   Cikti 3 x K nokta (z = 0); ugv.NavPath'e verilir. Duz parcalar arasindaki
%   her kosede rota, iki parcaya da tegeten R yaricapli bir yaydan doner.
%   Boylece yon (heading) sicramaz; lider de takipciler de keskin kose gormez.

if nargin < 3, ds = 0.25; end
M = size(W, 2);
pts = W(:, 1);
cur = W(:, 1);
for k = 2:M-1
    a = W(:, k) - W(:, k-1);  La = norm(a);  a = a / La;   % gelis yonu
    b = W(:, k+1) - W(:, k);  Lb = norm(b);  b = b / Lb;   % cikis yonu
    th = acos(max(min(a' * b, 1), -1));                   % donus acisi
    if th < 1e-6, continue; end
    tl = R * tan(th / 2);                                  % koseden yayin baslangicina mesafe
    assert(tl < La && tl < Lb, 'formation:corner', ...
           'Kose %d icin yaricap %.1f m cok buyuk (parcalar kisa).', k, R);
    A0 = W(:, k) - a * tl;                                 % yay baslangici
    pts = [pts, segment(cur, A0, ds)];                     %#ok<AGROW>
    turn = sign(a(1) * b(2) - a(2) * b(1));                % +1 sola, -1 saga
    C = A0 + R * turn * [-a(2); a(1)];                     % yay merkezi
    phi0 = atan2(A0(2) - C(2), A0(1) - C(1));
    n = max(2, ceil(R * th / ds));
    phi = phi0 + turn * th * (1:n) / n;
    pts = [pts, C + R * [cos(phi); sin(phi)]];             %#ok<AGROW>
    cur = W(:, k) + b * tl;                                % yay sonu
end
pts = [pts, segment(cur, W(:, end), ds)];
P = [pts; zeros(1, size(pts, 2))];
end

function S = segment(p, q, ds)
% p'den q'ya esit aralikli noktalar (p haric, q dahil)
n = max(1, ceil(norm(q - p) / ds));
S = p + (q - p) * (1:n) / n;
end
