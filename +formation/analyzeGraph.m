function an = analyzeGraph(g, F, verbose)
%ANALYZEGRAPH Ucmadan once: bu graf, agent kurali ve PX4 donguyle takipciler lideri nasil izler?
%
%   an = formation.analyzeGraph(g, cfg.formation)
%
%   Takipci i'nin hedefi, dinledigi komsularinin (g.parents{i}: lidere bir adim
%   daha yakin olanlar) ortalamasi + kendi ofseti (agentStep.m). Takipcilerin
%   lidere gore hatasi e icin
%       hedef - konum = -(N e)_i ,   N = Dp^-1 (Dp - Ap)   (takipciler arasi)
%   Dp: her takipcinin dinledigi komsu sayisi, Ap: kim kimi dinliyor.
%   N'in her ozdegeri mu icin bir mod vardir; agent'in konum dongusu (kpos),
%   PX4'un hiz PI dongusu (Kv, Ki) ve drone'un ivme gecikmesi (tau) ile o mod:
%       tau s^4 + s^3 + mu Kv s^2 + mu (Kv kpos + Ki) s + mu Ki kpos = 0
%   Dinleme liderden disa dogru (yonlu agac) oldugunda N ucgendir ve butun
%   ozdegerleri 1'dir: her takipci PX4'un kendi konum dongusu kadar hizli
%   toparlanir. Karsilikli dinlemede (ortalama) mu < 1 modlar cikar ve yavaslar.
%   Toparlanma suresi: modun 1 m'lik hatadan %2'nin altina kalici inme suresi
%   (dogrusal model, liderin ivmesi takipcilere tam aktarilmis; mesaj gecikmesi
%   ve doyma burada yok, onlari simulasyon gosterir).

if nargin < 3, verbose = true; end
Fl = g.followers;
an.lambdaL = sort(eig(g.L))';
an.connected = sum(abs(an.lambdaL) < 1e-9) == 1;
an.leaderNbrs = find(g.A(g.leader, :));
an.maxHops = max(g.hops(Fl));
an.allReachLeader = all(isfinite(g.hops(Fl)));
Dp = diag(sum(g.Ap(Fl, :), 2));
Nn = Dp \ (Dp - g.Ap(Fl, Fl));
an.mu = sort(real(eig(Nn)))';

an.settle = zeros(size(an.mu));  an.stable = true;
for k = 1:numel(an.mu)
    [an.settle(k), ok] = modeSettle(an.mu(k), F);
    an.stable = an.stable && ok;
end

if verbose
    fprintf('--- graf analizi (%s, %d drone, lider: drone %d) ---\n', g.type, size(g.A, 1), g.leader);
    fprintf('L ozdegerleri: %s -> bagli mi: %s\n', mat2str(an.lambdaL, 3), yn(an.connected));
    for i = Fl
        fprintf('  drone %d: lidere %d adim, dinledigi: %s\n', i, g.hops(i), mat2str(g.parents{i}));
    end
    fprintf('liderin konumunu goren: %s | lidere en uzak takipci: %d adim (%.0f ms)\n', ...
            mat2str(an.leaderNbrs), an.maxHops, 1000 * an.maxHops * F.dt);
    fprintf('N ozdegerleri: %s | PX4 dongusuyle mod basina %%98 toparlanma: %s s -> %s\n', ...
            mat2str(an.mu, 3), mat2str(an.settle, 3), yn(an.stable, 'kararli', 'KARARSIZ'));
end
end

function [ts, ok] = modeSettle(mu, F)
% Bir modun 1 m'lik hatadan toparlanmasi: agent konum dongusu + PX4 hiz PI + ivme gecikmesi.
Kp = F.kpos;  Kv = F.px4VelP(1);  Ki = F.px4VelI(1);  tau = F.px4Tau;  dt = F.dt;
e = 1;  v = 0;  a = 0;  iE = 0;
n = round(120 / dt);  lastBig = 0;
for k = 1:n
    vErr = -mu * (v + Kp * e);            % hiz komutu - hiz
    iE = iE + vErr * dt;
    aCmd = Kv * vErr + Ki * iE;
    a = a + dt * (aCmd - a) / tau;
    v = v + dt * a;
    e = e + dt * v;
    if abs(e) > 0.02, lastBig = k; end
end
ok = abs(e) < 0.02 && lastBig < n;
ts = lastBig * dt;
end

function s = yn(b, y, n)
if nargin < 2, y = 'evet'; n = 'HAYIR'; end
if b, s = y; else, s = n; end
end
