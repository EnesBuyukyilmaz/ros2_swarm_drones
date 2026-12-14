function [cmd, out, info] = agentStep(id, role, t, own, inbox, offset, ref, P)
%AGENTSTEP Bir drone'un bir kontrol turu (Gazebo'daki formation_agent ile ayni mantik).
%
%   [cmd, out, info] = formation.agentStep(id, role, t, own, inbox, offset, ref, P)
%
%   id      bu drone'un numarasi
%   role    'leader' | 'follower'
%   t       zaman [s]
%   own     struct p, v: kendi konumu ve hizi (ortak ENU frame) [3x1]
%   inbox   diger drone'lardan alinmis en son mesajlar (struct dizisi, alanlar asagida)
%   offset  3x1 slot ofseti, formasyon frame'inde (x ileri, y sol); lider icin 0
%   ref     sadece lider: rota referansi struct r, rd, rdd (3x1), psi, dpsi, ddpsi
%   P       ayarlar: nbrs (formasyon icin dinlenen komsular: lidere bir adim daha
%           yakin olanlar), kpos, vMax, Ds, gamma, range, maxAge
%
%   cmd     PX4'e gidecek: vel (hiz setpoint'i), acc (ivme ileri beslemesi) [3x1]
%   out     bu drone'un yayinladigi mesaj:
%             id, stamp, p, v        kendi durumu
%             xi    = p - o          formasyona gore konum (o: slot ofsetinin dunyadaki hali)
%             zeta  = v - o'         formasyona gore hiz
%             alpha                  formasyona gore ivme ileri beslemesi (liderin ivmesi, aktarilan)
%             psi, dpsi, ddpsi       formasyonun yonu ve turevleri
%   info    cbf (hiz komutu guvenlik icin degisti mi), hold (komsu mesaji yok)
%
%   Takipci: hedef = dinledigi komsularin xi/zeta/alpha ortalamasi + kendi ofseti;
%            hiz komutu = hedef hiz + kpos * (hedef konum - konum); sonra CBF.
%   Lider  : rota referansini ayni kuralla izler; carpismadan kacmaz.

info = struct('cbf', false, 'hold', false);
out = struct('id', id, 'stamp', t, 'p', own.p, 'v', own.v, 'xi', own.p, 'zeta', own.v, ...
             'alpha', zeros(3, 1), 'psi', 0, 'dpsi', 0, 'ddpsi', 0);

if strcmp(role, 'leader')
    cmd.vel = clampNorm(ref.rd + P.kpos * (ref.r - own.p), P.vMax);
    cmd.acc = ref.rdd;
    out.alpha = ref.rdd;
    out.psi = ref.psi;  out.dpsi = ref.dpsi;  out.ddpsi = ref.ddpsi;
    return;
end

% ---- takipci: formasyon komsularinin taze mesajlari
nb = inbox(ismember([inbox.id], P.nbrs) & (t - [inbox.stamp]) <= P.maxAge);
if isempty(nb)
    cmd.vel = zeros(3, 1);  cmd.acc = zeros(3, 1);             % komsu yok: yerinde bekle
    info.hold = true;
    return;
end

% 1) formasyonun yonu: komsularinkinin ortalamasi (mesaj yasi kadar ileri tasinmis)
age = t - [nb.stamp];
ph = [nb.psi] + age .* [nb.dpsi] + 0.5 * age.^2 .* [nb.ddpsi];
psi = atan2(mean(sin(ph)), mean(cos(ph)));
dpsi = mean([nb.dpsi] + age .* [nb.ddpsi]);
ddpsi = mean([nb.ddpsi]);

% 2) kendi slot ofsetim dunyada (ve turevleri)
c = cos(psi);  s = sin(psi);
o = [c * offset(1) - s * offset(2); s * offset(1) + c * offset(2); offset(3)];
so = [-o(2); o(1); 0];                                          % 90 derece dondurulmus
od = dpsi * so;
odd = ddpsi * so - dpsi^2 * [o(1:2); 0];

% 3) komsularin formasyona gore durumlari, bugune tasinmis; ortalamalari
xiBar = zeros(3, 1);  zetaBar = zeros(3, 1);  alphaBar = zeros(3, 1);
for k = 1:numel(nb)
    a = age(k);
    xiBar    = xiBar    + nb(k).xi + a * nb(k).zeta + 0.5 * a^2 * nb(k).alpha;
    zetaBar  = zetaBar  + nb(k).zeta + a * nb(k).alpha;
    alphaBar = alphaBar + nb(k).alpha;
end
n = numel(nb);
xiBar = xiBar / n;  zetaBar = zetaBar / n;  alphaBar = alphaBar / n;

% 4) hedef ve hiz komutu (PX4 hiz modunda; konum dongusu burada)
pSp = xiBar + o;
vSp = zetaBar + od;
cmd.acc = alphaBar + odd;
cmd.vel = clampNorm(vSp + P.kpos * (pSp - own.p), P.vMax);

% 5) carpisma onleme: yakindaki herkese karsi (formasyon komsusu olmasa da)
near = inbox([inbox.id] ~= id & (t - [inbox.stamp]) <= P.maxAge);
[vSafe, active] = formation.cbfVelocity(own.p, cmd.vel, near, t, P);
if active
    cmd.vel = vSafe;
    cmd.acc = zeros(3, 1);                                      % kacarken formasyon ivmesini birak
    info.cbf = true;
end

out.xi = own.p - o;
out.zeta = own.v - od;
out.alpha = alphaBar;                                           % liderin ivmesini aktar
out.psi = psi;  out.dpsi = dpsi;  out.ddpsi = ddpsi;
end

function v = clampNorm(v, vmax)
nv = norm(v);
if nv > vmax, v = v * (vmax / nv); end
end
