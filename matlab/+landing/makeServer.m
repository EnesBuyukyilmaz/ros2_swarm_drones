function [step, rec, node, rate, ctl] = makeServer(varargin)
%MAKESERVER Bir inis sunucusunu kurar; dongunun tek adimini (step) dondurur.
%
%   [step, rec, node, rate] = landing.makeServer('ns', '/landing/uav_3', 'tf', '/uav_3/tf', ...
%                                                'tagFrame', 'landing_pad_link_1', 'name', 'uav_3')
%   step()  bir dongu adimi (abonelikleri okur, gerekirse plan cozer ve yayinlar)
%   rec     landing.Recorder (cikista rec.save())
%   rate    cfg.landing.rate [Hz]
%   ctl     .phase()  drone_mission'in son fazi (<ns>/phase, or. 'INDI')
%           .hasPending() / .plotPending()  'deferPlot' acikken saklanan son kosunun grafigi
%   'deferPlot' true: kosu bitince grafik hemen cizilmez, son kosu saklanir; runServer butun drone'lar
%   inince (INDI / INIS_BASARISIZ) hepsini cizer (tek MATLAB surecinde cizim butun sunuculari durduruyordu)
%   Parametreler ve akis: help landing.runServer. Ayni MATLAB surecinde birden cok sunucu
%   (runServer 'servers'): her birinin kendi node'u ve durumu var, adimlari sirayla calisir;
%   suru gorevinde 3 ayri MATLAB yerine tek surec (~2 GB yerine ~6 GB bellek).

ip = inputParser;
ip.addParameter('ns', '/landing', @(x) ischar(x) || isstring(x));
ip.addParameter('tf', '', @(x) ischar(x) || isstring(x));
ip.addParameter('tagFrame', 'landing_pad_link', @(x) ischar(x) || isstring(x));
ip.addParameter('name', '', @(x) ischar(x) || isstring(x));
ip.addParameter('plot', true, @(x) islogical(x) || isnumeric(x));
ip.addParameter('deferPlot', false, @(x) islogical(x) || isnumeric(x));
% Hedef UGV'nin kendi odometrisi (or. '/a200_0002/odometry/global'): plandaki UGV HIZI bundan olculur.
% Yol geometrisi lider UGV'nin Nav2 yolundan (takipciler ona gore sabit ofsette) gelir; ama hedef UGV
% dururken lider gidiyorsa hiz liderinkinden alinirsa hedef 'kacan' bir pad sanilir, yol sonu tfMax'i
% ~3 s'ye indirir ve 13 m'lik alcalma cozulemez (3-7 s cozum, 'GEC KALDI': drone'a hic plan gitmez).
ip.addParameter('ugvSpeedOdom', '', @(x) ischar(x) || isstring(x));
ip.parse(varargin{:});
op = ip.Results;
for f = {'ns', 'tf', 'tagFrame', 'name', 'ugvSpeedOdom'}, op.(f{1}) = char(op.(f{1})); end
op.plot = logical(op.plot);
root = fileparts(fileparts(mfilename('fullpath')));
cfg  = config();
T    = cfg.landing.topics;
for f = fieldnames(T)'                               % /landing/* -> <ns>/*
    if startsWith(T.(f{1}), '/landing/'), T.(f{1}) = [op.ns T.(f{1})(9:end)]; end
end
if ~isempty(op.tf), T.tf = op.tf; end
h    = cfg.landing.targetHeight;
tagName = '';  if ~isempty(op.name), tagName = [op.name '_']; end

nodeName = '/matlab_landing';  if ~isempty(op.name), nodeName = [nodeName '_' op.name]; end
node  = ros2node(nodeName);
inbox = landing.Inbox(3.0, op.tagFrame);
latched = {'Durability', 'transientlocal', 'Reliability', 'reliable', 'History', 'keeplast', 'Depth', 1};
% Callback yok: her dongude LatestMessage okunur (bkz. landing.Inbox).
sub.tf    = ros2subscriber(node, T.tf,         'tf2_msgs/TFMessage');
sub.drone = ros2subscriber(node, T.droneState, 'nav_msgs/Odometry');
sub.ugv   = ros2subscriber(node, T.ugvOdom,    'nav_msgs/Odometry');
hedefInbox = [];                                     % hedef UGV'nin hizi icin (bos: lider UGV'ninki)
if ~isempty(op.ugvSpeedOdom) && ~strcmp(op.ugvSpeedOdom, T.ugvOdom)
    sub.hedef  = ros2subscriber(node, op.ugvSpeedOdom, 'nav_msgs/Odometry');
    hedefInbox = landing.Inbox(3.0, op.tagFrame);
end
sub.ref   = ros2subscriber(node, T.px4Ref,     'sensor_msgs/NavSatFix', latched{:});
% yol buyuk ve seyrek (~1 Hz): yalnizca geldiginde callback ile (bkz. dosya basi, CPU)
sub.plan  = ros2subscriber(node, T.ugvPlan,    'nav_msgs/Path',         @(m) inbox.onPlan(m), latched{:});
sub.act   = ros2subscriber(node, T.active,     'std_msgs/Bool',         latched{:});
sub.ctrl  = ros2subscriber(node, T.controller, 'std_msgs/String',       latched{:});
sub.phase = ros2subscriber(node, [op.ns '/phase'], 'std_msgs/String',  latched{:});   % drone_mission fazi
pub  = ros2publisher(node, T.trajectory, 'trajectory_msgs/MultiDOFJointTrajectory');
pubR = ros2publisher(node, T.rendezvous, 'geometry_msgs/PointStamped');
pubS = ros2publisher(node, T.ugvStop,    'geometry_msgs/PointStamped');
pubP = ros2publisher(node, T.pad,        'geometry_msgs/PointStamped');
pubB = ros2publisher(node, T.ugvBrake,   'std_msgs/Float64MultiArray');
msgR = ros2message(pubR);  msgS = ros2message(pubS);  msgP = ros2message(pubP);   % sablonlar (~0.4 s)
msgB = ros2message(pubB);

model = uav.UAVModel(cfg.nDim, cfg.uav.vMax, cfg.uav.aMax, cfg.uav.vzUpMax, cfg.uav.vzDownMax);
pc = cfg.plan;  pc.N = cfg.landing.N;  pc.solver = cfg.landing.solver;  pc.tfMin = cfg.landing.tfMin;
opt = planner.TrajectoryOptimizer(model, ugv.NavPath([0 20; 0 0; 0 0], cfg.landing.ugvSpeed), pc);
warning('off', 'TrajectoryOptimizer:noConvergence');

% JIT isinmasi: ilk cozumler yavas; ucusa denk gelmesin
x0w = [0; -5; 8; 0; 0; 0];
sw = opt.solve(x0w, 0, []);
for k = 1:3, opt.solve(x0w, 0, struct('X', sw.X, 'U', sw.U, 'tf', sw.tf)); end
landing.trajectoryMsg(sw, 0, 'px4_local_enu');          % mesaj sablonlari (~0.4 s, bir kez)
% son plan (frenleyen hedef) isinmasi: ilk BrakingPath cozumu ~0.35 s surdu
bw = ugv.BrakingPath(ugv.NavPath([0 20; 0 0; 1 1], 1.0), 1.0, cfg.landing.finalDecel);
tk = linspace(0, bw.Tb, pc.N + 1);  xw = [bw.position(0) - [0.3; 0; 0]; bw.velocity(0)];
XF = [bw.position(tk); bw.velocity(tk)];  XF(:, 1) = xw;
opt.setPath(bw);  opt.setTfMin(bw.Tb);
opt.solve(xw, 0, struct('X', XF, 'U', bw.acceleration(tk), 'tf', bw.Tb));
opt.setTfMin(pc.tfMin);
% Grafik isinmasi: ilk figure + exportgraphics 5-25 s surebiliyor; kosu
% sonundaki grafik (landing.plotRun) sunucuyu bu kadar bloklamasin.
if op.plot
    fw = figure('Visible', 'off');  tiledlayout(fw, 2, 2);  nexttile;  plot3(1:3, 1:3, 1:3);  nexttile;  semilogy(1:3);
    exportgraphics(fw, [tempname '.png']);  close(fw);
end

A = cfg.landing.accept;
prev = [];  prevStamp = NaN;  lastPrint = -inf;  lastWhy = '';
% kosu durumu: kosu = inis aktif ve drone durumu geliyor
wasRunning = false;  runStart = 1;  plotted = false;  hasFig = false;  pathP = [];
pending = [];                                         % deferPlot: cizilmeyi bekleyen son kosu
final = false;  marks = [];
lastDroneT = NaN;  lastDroneWall = tic;
logFile = fullfile(root, 'data', ['landing_log_' tagName char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) '.mat']);
rec = landing.Recorder(logFile, cfg);

fprintf('landing server hazir: %d Hz, N = %d, hedef pad + %.2f m, tfMin %.1f s, son yaklasma < %.1f m\n', ...
        cfg.landing.rate, pc.N, h, pc.tfMin, cfg.landing.finalDistance);
fprintf('  topic''ler %s/*, tag %s (%s), UGV %s (hiz: %s), grafik %s\n', op.ns, op.tagFrame, T.tf, T.ugvOdom, ...
        tern(isempty(hedefInbox), T.ugvOdom, op.ugvSpeedOdom), tern(op.plot, 'acik', 'kapali'));
% Hazir oldugumuzu kalici yayinla: suru gorevi (suru_gorev.py) inise gecmeden bunu bekler
pubReady = ros2publisher(node, [op.ns '/server_ready'], 'std_msgs/Bool', latched{:});
msgReady = ros2message(pubReady);  msgReady.data = true;  send(pubReady, msgReady);
tStart = tic;
step = @stepOnce;
rate = cfg.landing.rate;
ctl = struct('phase', @currentPhase, 'hasPending', @hasPending, 'plotPending', @plotPending);

    function stepOnce()
        if hasFig, drawnow limitrate; end            % acik grafik pencereleri tepki versin
        inbox.onActive(sub.act.LatestMessage);
        inbox.onController(sub.ctrl.LatestMessage);
        inbox.onRef(sub.ref.LatestMessage);
        inbox.onDrone(sub.drone.LatestMessage);
        inbox.onUgv(sub.ugv.LatestMessage);
        if ~isempty(hedefInbox), hedefInbox.onUgv(sub.hedef.LatestMessage); end
        inbox.onTf(sub.tf.LatestMessage);

        % drone_mission kapanirsa /landing/active son degerinde (true) kalir;
        % drone durumu 3 s gelmezse kosu bitmis sayilir.
        d = inbox.latestDrone();
        if ~isempty(d) && d.t ~= lastDroneT, lastDroneT = d.t;  lastDroneWall = tic; end
        droneGone = isempty(d) || toc(lastDroneWall) > 3.0;
        running = inbox.active && ~droneGone;
        if running && ~wasRunning                    % yeni kosu: grafik bu satirdan baslar
            runStart = numel(rec.rows) + 1;  plotted = false;  final = false;  marks = [];  prev = [];
        end
        if ~running && wasRunning && ~plotted        % kosu bitti: grafigi goster
            plotted = true;  showRun();
        end
        wasRunning = running;
        if ~inbox.active
            prev = [];  report('iniş aktif degil');  return;
        end
        if droneGone, report('drone durumu gelmiyor (drone_mission kapali mi?)');  return; end
        if d.t <= prevStamp, report('yeni drone durumu yok');  return; end
        V = ugvSpeed(inbox.controller);

        [snap, tTag, why] = landing.buildSnapshot(inbox, cfg, d.t, V);
        if isempty(snap), report(why);  return; end
        loc = est.locateUgv(snap, cfg.est);
        pathP = loc.path.P;
        if ~final                                    % tag'den olculen pad her dongude: drone_mission duran
            sendPoint(pubP, msgP, loc.pad, tTag, 'px4_local_enu');   % UGV'ye plansiz (tag ile) inebilsin
        end
        if final                                     % son yaklasma: yalnizca pad olcumu
            finalStep(loc, d, tTag, V);
            return;
        end
        why = pathCheck(loc);
        if ~isempty(why), report(why);  return; end
        [path, why] = landing.targetPath(loc, cfg, d.t - tTag, V);
        if isempty(path)
            report(why);
            if ~plotted && startsWith(why, 'UGV yolunun sonunda')
                plotted = true;  showRun();
            end
            return;
        end

        % Son yaklasma mi? (drone - pad, plan anina kaydirilmis pad ile)
        target0 = path.position(0);
        goFinal = norm(d.p - (target0 - [0; 0; h])) < cfg.landing.finalDistance;
        if goFinal
            % pad durana kadar frenler; yol yetmiyorsa daha sert (A200 1 m/s^2)
            rem = loc.path.length - (loc.s0 + V * (d.t - tTag));
            aB  = min(max(cfg.landing.finalDecel, V^2 / (2 * max(rem - 0.3, 0.3))), 1.0);
            bpath = ugv.BrakingPath(path, V, aB);
            tfF = max(bpath.Tb, pc.tfMin);
            opt.setPath(bpath);  opt.setTfMin(tfF);
        else
            opt.setPath(path);
        end
        x0 = [d.p; d.v];
        if goFinal
            % baslangic tahmini: frenleyen hedefin kendisi (tutarli; az iterasyonla yakinsar)
            tk = linspace(0, tfF, pc.N + 1);
            XF = [bpath.position(tk); bpath.velocity(tk)];  XF(:, 1) = x0;
            guess = struct('X', XF, 'U', bpath.acceleration(tk), 'tf', tfF);
        else
            guess = landing.shiftGuess(prev, d.t - prevStamp, pc.N, pc.tfMin);
        end
        try
            sol = opt.solve(x0, 0, guess);
        catch e
            opt.setTfMin(pc.tfMin);
            report(['optimizer: ' e.message]);  return;
        end
        opt.setTfMin(pc.tfMin);
        ok = sol.maxIneqViol < A.maxIneqViol && sol.termPosErr < A.termPosErr && sol.maxDefect < A.maxDefect;
        stale = sol.solveTime > cfg.landing.maxSolveTime;     % gec kalmis plan: drone'u sicratir
        if stale
            prev = sol;  prevStamp = d.t;                      % yine de sicak baslangic icin sakla
        elseif ok
            send(pub, landing.trajectoryMsg(sol, d.t, 'px4_local_enu'));
            prev = sol;  prevStamp = d.t;
            plotted = false;                          % yeni yol: sonunda yine ciz
            if goFinal
                startFinal(sol, loc, snap, d, tTag, bpath, target0);
            end
        end

        rec.add(struct('tState', d.t, 'tTag', tTag, 'solveMs', sol.solveTime * 1e3, 'tf', sol.tf, ...
                            'accepted', ok && ~stale, 'why', tern(stale, 'gec', ''), 'drone', d.p, 'pad', loc.pad, ...
                            'target', target0, 's0', loc.s0, 'offset', loc.offset, 'termPosErr', sol.termPosErr, ...
                            'ugv', ugvLocal()));
        if toc(tStart) - lastPrint > 1.0
            lastPrint = toc(tStart);
            fprintf('[%7.2f] plan %s | cozum %4.0f ms, tf %5.2f s | drone->hedef %.2f m (yatay %.2f) | tag %.2f s | UGV %.2f m/s, s0 %.1f m\n', ...
                    d.t, tern(stale, 'GEC KALDI', tern(ok, 'gonderildi', 'REDDEDILDI')), sol.solveTime * 1e3, sol.tf, ...
                    norm(d.p - target0), norm(d.p(1:2) - target0(1:2)), d.t - tTag, V, loc.s0);
        end
    end

    function V = ugvSpeed(controller)
        % UGV hizi = min(controller'in nominal hizi, odometriden olculen hiz).
        % UGV dururken / yerinde donerken hedef onune kacmasin diye olculen
        % hiz kullanilir; nominal (FollowPath 1.0, Precise 0.5) ust sinirdir.
        if isfield(cfg.est.ugvSpeed, controller)
            Vnom = cfg.est.ugvSpeed.(controller);
        else
            Vnom = cfg.landing.ugvSpeed;
        end
        if isempty(hedefInbox)
            Vmeas = inbox.ugvSpeed(cfg.landing.speedWindow);
        else
            Vmeas = hedefInbox.ugvSpeed(cfg.landing.speedWindow);   % hedef UGV dururken V ~ 0: sabit pad
        end
        if isnan(Vmeas), Vmeas = Vnom; end
        V = max(min(Vnom, Vmeas), cfg.landing.minSpeed);   % NavPath V > 0 ister
    end

    function why = pathCheck(loc)
        % Eldeki UGV yolu guncel mi? Nav2 yeni /plan yayinlamadiysa (or. ayni
        % hedef tekrar gonderildi) yol eski kalir; onunla planlanirsa drone
        % UGV'den uzakta bir yere iner. UGV yoldan uzaksa ya da yolun tersine
        % gidiyorsa plan uretilmez.
        why = '';
        if abs(loc.lateral) > cfg.landing.maxLateral
            why = sprintf('UGV yoldan %.1f m uzakta (yol guncel degil)', abs(loc.lateral));
            return;
        end
        [v, dirYaw] = inbox.ugvSpeed(cfg.landing.speedWindow);
        if v > cfg.landing.dirCheckSpeed && cos(dirYaw - loc.pathYaw) < 0
            why = 'UGV yolun tersine gidiyor (yol guncel degil)';
        end
    end

    function startFinal(sol, loc, snap, d, tTag, bpath, target0)
        % Bulusma noktasi = son planin bitisi (frenleyen pad'in durdugu yer +
        % targetHeight). UGV base_link'inin duracagi yol noktasi (map): yol boyu
        % s0 + V*(plan ani - tag ani) + D (targetPath + BrakingPath ile ayni
        % model). Yerel yol map yolunun otelenmisi; yay uzunluklari ayni.
        R  = sol.X(1:3, end);
        s  = loc.path.s;
        sR = min(max(loc.s0 + bpath.v0 * (d.t - tTag) + bpath.D, 0), s(end));
        [su, iu] = unique(s);
        stopMap = interp1(su', snap.plan.P(:, iu)', sR)';
        msgB.data = [d.t; bpath.v0; bpath.a];
        send(pubB, msgB);
        sendPoint(pubR, msgR, R, d.t, 'px4_local_enu');
        sendPoint(pubS, msgS, stopMap, d.t, 'map');
        final = true;
        marks = struct('t', d.t, 'rendezvous', R, 'ugvStop', stopMap(1:2) + loc.mapToLocal);
        fprintf(['[SON] drone-pad %.2f m < %.1f m -> frenleme %.2f m/s, %.2f m/s^2 (%.1f s, %.2f m): ', ...
                 'bulusma noktasi (%.2f, %.2f, %.2f), plan %.2f s, terminal hiz %.2f m/s; UGV map (%.2f, %.2f)''de duracak.\n'], ...
                norm(d.p - (target0 - [0; 0; h])), cfg.landing.finalDistance, bpath.v0, bpath.a, bpath.Tb, bpath.D, ...
                R, sol.tf, norm(sol.X(4:6, end)), stopMap(1:2));
    end

    function finalStep(loc, d, tTag, V)
        % Son yaklasma: drone_mission'in hizalanmasi icin tag'den olculen pad.
        sendPoint(pubP, msgP, loc.pad, tTag, 'px4_local_enu');
        rec.add(struct('tState', d.t, 'tTag', tTag, 'solveMs', NaN, 'tf', NaN, 'accepted', false, ...
                       'why', 'son', 'drone', d.p, 'pad', loc.pad, 'target', [], 's0', loc.s0, ...
                       'offset', loc.offset, 'termPosErr', NaN, 'ugv', ugvLocal()));
        if toc(tStart) - lastPrint > 1.0
            lastPrint = toc(tStart);
            fprintf('[SON] pad (tag): drone yatay %.2f m, %.2f m yukarida | UGV %.2f m/s\n', ...
                    norm(d.p(1:2) - loc.pad(1:2)), d.p(3) - loc.pad(3), V);
        end
    end

    function sendPoint(pb, m, p, t, frame)
        m.header.stamp.sec = int32(floor(t));
        m.header.stamp.nanosec = uint32(min(round((t - floor(t)) * 1e9), 999999999));
        m.header.frame_id = frame;
        m.point.x = p(1);  m.point.y = p(2);  m.point.z = p(3);
        send(pb, m);
    end

    function u = ugvLocal()
        % UGV'nin kendi (EKF/GPS) konumu, drone yerel ENU'da [2x1]; yoksa [].
        u = [];
        if isempty(inbox.G) || isempty(inbox.ref), return; end
        [oE, oN] = est.llToEnu(inbox.ref.lat, inbox.ref.lon, cfg.est.datumLat, cfg.est.datumLon);
        u = inbox.G(end, 2:3)' - [oE; oN];
    end

    function f = currentPhase()
        m = sub.phase.LatestMessage;
        if isempty(m), f = ''; else, f = char(m.data); end
    end

    function b = hasPending()
        b = ~isempty(pending);
    end

    function plotPending()
        if isempty(pending), return; end
        p = pending;  pending = [];
        drawRun(p.rows, p.pathP, p.marks);
    end

    function showRun()
        if ~op.plot, return; end                 % grafik istenmedi
        if op.deferPlot                          % butun inisler bitince (runServer)
            pending = struct('rows', {rec.rows(runStart:end)}, 'pathP', pathP, 'marks', marks);
            fprintf('[grafik] kosu saklandi; butun drone''lar inince cizilecek\n');
            return;
        end
        drawRun(rec.rows(runStart:end), pathP, marks);
    end

    function drawRun(rows, pP, mk)
        png = fullfile(root, 'data', ['landing_plot_' tagName char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) '.png']);
        try
            landing.plotRun(rows, pP, cfg, png, mk);
            hasFig = true;
            fprintf('[grafik] kosu cizildi: %s\n', png);
        catch e
            fprintf('[grafik] cizilemedi: %s\n', e.message);
        end
    end

    function report(msg)
        % Plan yapilmayan dongu; drone/UGV izi grafikte kesilmesin diye son
        % durumlari da yazilir.
        dd = inbox.latestDrone();
        if isempty(dd), tS = NaN;  dp = []; else, tS = dd.t;  dp = dd.p; end
        rec.add(struct('tState', tS, 'tTag', NaN, 'solveMs', NaN, 'tf', NaN, 'accepted', false, ...
                       'why', msg, 'drone', dp, 'pad', [], 'target', [], 's0', NaN, 'offset', [], ...
                       'termPosErr', NaN, 'ugv', ugvLocal()));
        if ~strcmp(msg, lastWhy) || toc(tStart) - lastPrint > 2.0
            fprintf('[bekliyor] %s\n', msg);
            lastWhy = msg;  lastPrint = toc(tStart);
        end
    end

end

function s = tern(c, a, b)
if c, s = a; else, s = b; end
end
