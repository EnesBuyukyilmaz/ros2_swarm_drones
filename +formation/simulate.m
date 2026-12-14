function log = simulate(cfg)
%SIMULATE Lider drone'u izleyen surunun formasyon simulasyonu (Gazebo'daki yapinin aynisi).
%
%   log = formation.simulate(cfg)      % ayarlar: cfg.formation
%
%   Her dt'de (drone_mission gibi 20 ms):
%     1) her drone'un agent'i (formation.agentStep) bir onceki turda gelen
%        mesajlardan PX4'e hiz setpoint'i + ivme ileri beslemesi uretir ve
%        kendi mesajini yayinlar (mesajlar bir sonraki turda teslim edilir)
%     2) her drone'un PX4'u (formation.px4Plant) bu komutu uygular
%   Lider rotayi izler; takipciler dinledikleri komsularin (lidere bir adim daha
%   yakin olanlar) ortalamasina gore slotlarinda durur; yakinlasan takipci kendi
%   hizini CBF ile suzer (CBF icin yakindaki herkesin mesaji kullanilir).
%   switchTime'da ikinci sekle gecilir; slotlar (yer istasyonundan bir kez)
%   Macar algoritmasiyla atanir.

F = cfg.formation;  N = F.N;  dt = F.dt;  Ld = F.leader;
routeP = formation.waypointPath(F.waypoints, F.cornerRadius);
route = ugv.NavPath(routeP, 1.0);                 % hiz 1 -> zaman = yay uzunlugu
T = min(F.T, routeTime(route.L, F));               % rota sonunda yumusakca durur
g = formation.buildGraph(N, F.graph, Ld);
an = formation.analyzeGraph(g, F);
fol = g.followers;

% agent ayarlari: formasyon icin dinlenen komsular = lidere bir adim daha yakin olanlar
for i = 1:N
    AP(i) = struct('nbrs', g.parents{i}, 'kpos', F.kpos, 'vMax', F.vMax, 'Ds', F.Ds, ...
                   'gamma', F.cbfGamma, 'range', F.cbfRange, 'maxAge', 0.5); %#ok<AGROW>
end

% ---- baslangic: lider rotanin basinda, takipciler cevresinde, havada asili
rng(F.seed);
ref0 = leaderRef(route, F, 0);
P0 = zeros(3, N);  P0(:, Ld) = ref0.r;  placed = Ld;
for i = fol
    while true
        c = [ref0.r(1:2) + (2 * rand(2, 1) - 1) * F.initSpread; F.altitude + (2 * rand - 1)];
        if min(vecnorm(P0(:, placed) - c)) >= F.initMinSep, break; end
    end
    P0(:, i) = c;  placed(end+1) = i; %#ok<AGROW>
end
for i = 1:N
    S(i) = struct('p', P0(:, i), 'v', zeros(3, 1), 'a', zeros(3, 1), 'iErr', zeros(3, 1)); %#ok<AGROW>
end
[D, slotOf] = setShape(F.shapes{1}, P0(:, fol), ref0.r, ref0.psi, [], true);
switched = false;  tSwitch = NaN;

% ilk mesajlar: herkesin bildigi kendi durumu (yon bilgisi henuz yok)
for i = 1:N
    inbox(i) = struct('id', i, 'stamp', -dt, 'p', S(i).p, 'v', S(i).v, 'xi', S(i).p - D(:, slotOf(i)), ...
                      'zeta', S(i).v, 'alpha', zeros(3, 1), 'psi', 0, 'dpsi', 0, 'ddpsi', 0); %#ok<AGROW>
end

% ---- kayit
K = floor(T / dt) + 1;
log = struct('t', zeros(1, K), 'P', zeros(3, N, K), 'V', zeros(3, N, K), 'Vcmd', zeros(3, N, K), ...
             'err', zeros(N, K), 'psiL', zeros(1, K), 'psiEst', zeros(N, K), 'rL', zeros(3, K), ...
             'nActive', zeros(1, K), 'hold', zeros(1, K), 'minDist', zeros(1, K));

for k = 1:K
    t = (k - 1) * dt;
    ref = leaderRef(route, F, t);
    if ~switched && numel(F.shapes) > 1 && t >= F.switchTime
        [D, slotOf] = setShape(F.shapes{2}, [S(fol).p], S(Ld).p, ref.psi, slotOf, F.reassign);
        switched = true;  tSwitch = t;
    end

    % 1) agent'lar (hepsi bir onceki turun mesajlarini gorur)
    nAct = 0;  nHold = 0;
    for i = 1:N
        role = 'follower';  if i == Ld, role = 'leader'; end
        [cmd(i), out(i), info] = formation.agentStep(i, role, t, S(i), inbox, D(:, slotOf(i)), ref, AP(i)); %#ok<AGROW>
        nAct = nAct + info.cbf;  nHold = nHold + info.hold;
    end

    % kayit (bu anin durumu) ve gercek formasyon hatasi (liderin gercek yonuyle)
    Pk = [S.p];
    c = cos(ref.psi);  s = sin(ref.psi);
    Dk = D(:, slotOf);
    tgt = Pk(:, Ld) + [c * Dk(1, :) - s * Dk(2, :); s * Dk(1, :) + c * Dk(2, :); Dk(3, :)];
    err = vecnorm(Pk - tgt);  err(Ld) = norm(Pk(:, Ld) - ref.r);
    dmin = inf;
    for i = 1:N-1
        dmin = min(dmin, min(vecnorm(Pk(:, i+1:N) - Pk(:, i))));
    end
    log.t(k) = t;  log.P(:, :, k) = Pk;  log.V(:, :, k) = [S.v];  log.Vcmd(:, :, k) = [cmd.vel];
    log.err(:, k) = err';  log.psiL(k) = ref.psi;  log.psiEst(:, k) = [out.psi]';  log.rL(:, k) = ref.r;
    log.nActive(k) = nAct;  log.hold(k) = nHold;  log.minDist(k) = dmin;

    % 2) mesajlar bir sonraki turda teslim; PX4'lar komutu uygular
    inbox = out;
    for i = 1:N
        S(i) = formation.px4Plant(S(i), cmd(i), dt, F);
    end
end

log.cfg = F;  log.graph = g;  log.an = an;  log.tSwitch = tSwitch;
log.routeP = routeP;  log.shapes = F.shapes;  log.leader = Ld;
log.qpOk = log.hold == 0;

    function [Dn, slots] = setShape(name, Pf, pL, psiL, prev, reassign)
        % Slot ofsetleri (liderin slotu orijinde) ve hangi drone hangi slotta.
        Dn = formation.shapeOffsets(name, N, F.spacing);
        [~, ls] = min(vecnorm(Dn));
        Dn = Dn - Dn(:, ls);                             % lider slotu = orijin
        fs = setdiff(1:N, ls);                           % takipci slotlari
        slots = zeros(1, N);  slots(Ld) = ls;
        if reassign || isempty(prev)
            cc = cos(psiL);  ss = sin(psiL);
            Rs = pL + [cc * Dn(1, fs) - ss * Dn(2, fs); ss * Dn(1, fs) + cc * Dn(2, fs); Dn(3, fs)];
            slots(fol) = fs(formation.assignSlots(Pf, Rs));
        else
            [~, ord] = sort(prev(fol));                  % takipciler eski sirasini korur
            slots(fol(ord)) = fs;
        end
    end
end

function ref = leaderRef(route, F, t)
% Liderin rota referansi (konum, hiz, ivme) ve rota yonu (turevleriyle).
h = 0.05;
[r, psi] = pose(route, F, t);
[rp, psip] = pose(route, F, t + h);
[rm, psim] = pose(route, F, max(t - h, 0));
hm = min(h, t);
w = @(a) angle(exp(1i * a));
ref.r = r;  ref.psi = psi;
ref.rd = (rp - rm) / (h + hm);
ref.rdd = (rp - 2 * r + rm) / h^2 * (t >= h);
ref.dpsi = w(psip - psim) / (h + hm);
ref.ddpsi = (w(psip - psi) - w(psi - psim)) / h^2 * (t >= h);
end

function [r, psi] = pose(route, F, t)
s = routeS(route.L, F, t);
p = route.position(s);
r = [p(1:2); F.altitude];
psi = route.heading(s);
end

function s = routeS(L, F, t)
% Rotada alinan yol (formation_agent::routeS ile ayni): rampTime'da hizlan, leaderSpeed ile
% git, sonda rampTime'da yavaslayip dur; kisa rotada ucgen profil.
a = F.leaderSpeed / F.rampTime;
v = min(F.leaderSpeed, sqrt(L * a));  tr = v / a;
T = L / v + tr;
if t <= 0
    s = 0;
elseif t < tr
    s = 0.5 * a * t^2;
elseif t < T - tr
    s = v * (t - tr / 2);
elseif t < T
    s = L - 0.5 * a * (T - t)^2;
else
    s = L;
end
end

function T = routeTime(L, F)
a = F.leaderSpeed / F.rampTime;
v = min(F.leaderSpeed, sqrt(L * a));
T = L / v + v / a;
end
