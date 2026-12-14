function recs = runServer(maxDuration, varargin)
%RUNSERVER Canli inis planlayicisi: ROS 2 -> est.locateUgv -> optimizer -> ROS 2.
%
%   landing.runServer()          % Ctrl+C ile durdurulana kadar
%   landing.runServer(120)       % 120 s sonra durur
%
%   Birden cok inen drone (her birine ayri sunucu; suru gorevi, gorev.sh):
%   landing.runServer(Inf, 'ns', '/landing/uav_3', 'tf', '/uav_3/tf', ...
%                     'tagFrame', 'landing_pad_link_1', 'name', 'uav_3')
%     ns       /landing/* topic'lerinin oneki (drone_mission landing_ns ile ayni)
%     tf       AprilTag'in camera_link -> tag frame yayini (o drone'un apriltag_node'u)
%     tagFrame hedef UGV'nin tag frame'i: landing_pad_link (ID 0, lider), landing_pad_link_1, _2
%     name     node adi ve kayit/grafik dosyalarinin eki
%     plot     true (varsayilan): kosu bitince grafik (landing.plotRun) cizilir ve data/'ya
%              yazilir; false: grafik yok, baslangictaki grafik isinmasi da yapilmaz
%   Ayni MATLAB surecinde birden cok sunucu (suru gorevi; her MATLAB ~2 GB, 3 ayri surec bellegi
%   tuketiyordu): 'servers' her biri yukaridaki parametrelerin hucresi olan liste:
%   landing.runServer(Inf, 'servers', {{'ns', '/landing/uav_3', 'tf', '/uav_3/tf', 'name', 'uav_3'}, ...
%                                      {'ns', '/landing/uav_5', 'tf', '/uav_5/tf', ...
%                                       'tagFrame', 'landing_pad_link_1', 'name', 'uav_5'}})
%     Sunucular sirayla kurulur (her biri hazir olunca kendi server_ready'sini yayinlar), sonra
%     her dongude adimlari sirayla calisir (bkz. landing.makeServer).
%   UGV yolu, hizi ve odometrisi hep liderinki (cfg.landing.topics). Takipci UGV'ye inerken
%   est.locateUgv'nin tag - GPS farki (loc.offset) lider ile takipci arasindaki ofset olur:
%   yol o kadar kaydirilir, UGV durma noktasi liderin yolunda kalir (lider frenlenir).
%
%   Her 1/cfg.landing.rate saniyede (varsayilan 100 ms):
%     1) /landing/active false ise bekler (sicak baslangic sifirlanir).
%     2) Tag cfg.landing.tagMaxAge'den eskiyse YENI PLAN URETMEZ; drone
%        drone_mission'da elindeki son plani izlemeye devam eder.
%     3) est.locateUgv (tag aninda) -> landing.targetPath (pad + targetHeight,
%        plan anina kaydirilmis) -> optimizer (onceki cozumden sicak baslangic).
%     4) Cozum kullanilabilirse (cfg.landing.accept) /landing/trajectory'ye
%        yayinlanir. Plan ani = drone durumunun damgasi (sim zamani).
%     5) Son yaklasma: drone - pad < cfg.landing.finalDistance olunca son plan
%        pad'in cfg.landing.finalDecel ile durdugu hedefe (ugv.BrakingPath)
%        cozulur: terminal hiz 0, bitis noktasi = bulusma (durma) noktasi.
%        Yayinlanir: plan, /landing/rendezvous (drone yerel ENU),
%        /landing/ugv_stop (UGV base_link'in duracagi nokta, map),
%        /landing/ugv_brake [t0 v0 a] (UGV'ye ayni hiz profili). Sonra planlama
%        durur, yalnizca tag'den olculen pad (/landing/pad) yayinlanir. UGV'yi
%        durdurma, hizalanma ve inis drone_mission'da.
%   'plot' acikken (varsayilan) kosu bittiginde (inis bitti / iptal / drone_mission
%   kapandi) ya da UGV yolun sonuna geldiginde kosunun grafigi (landing.plotRun)
%   ekrana gelir ve data/landing_plot_<zaman>.png'ye yazilir.
%   CPU: UGV yolu (binlerce noktalik nav_msgs/Path) callback ile, yalnizca yeni yol
%   geldiginde okunur. LatestMessage her okumada mesajin tamamini donusturuyor
%   (3000 noktada ~57 ms); 10 Hz'de okumak bos sunucuya ~%55 CPU yediriyordu.
%   Cikista tum dongu kaydi data/landing_log_<zaman>.mat'a yazilir.

if nargin < 1 || isempty(maxDuration), maxDuration = inf; end
if numel(varargin) >= 2 && strcmp(varargin{1}, 'servers')
    specs = varargin{2};
else
    specs = {varargin};
end
n = numel(specs);
steps = cell(1, n);  recs = cell(1, n);  nodes = cell(1, n);
cleaners = cell(1, n);                                   % cikista (Ctrl+C dahil) kayitlar yazilir
ctls = cell(1, n);
for i = 1:n
    spec = specs{i};
    if n > 1, spec = [spec, {'deferPlot', true}]; end   % tek surecte grafik inisler bitince (asagida)
    [steps{i}, recs{i}, nodes{i}, rate, ctls{i}] = landing.makeServer(spec{:});
    rc = recs{i};
    cleaners{i} = onCleanup(@() rc.save());
end
if n > 1, fprintf('%d inis sunucusu tek surecte calisiyor\n', n); end
r = ros2rate(nodes{1}, rate);
tStart = tic;
tKontrol = tic;
while toc(tStart) < maxDuration
    waitfor(r);
    for i = 1:n
        steps{i}();
    end
    % saniyede bir: butun drone'lar indiyse (ya da inisi basarisizsa) saklanan grafikleri ciz
    if n > 1 && toc(tKontrol) > 1.0
        tKontrol = tic;
        fazlar = cellfun(@(c) c.phase(), ctls, 'UniformOutput', false);
        bitti = all(ismember(fazlar, {'INDI', 'INIS_BASARISIZ'}));
        if bitti && any(cellfun(@(c) c.hasPending(), ctls))
            fprintf('[grafik] butun inisler bitti (%s): grafikler ciziliyor\n', strjoin(fazlar, ', '));
            for i = 1:n, ctls{i}.plotPending(); end
        end
    end
end
if n == 1, recs = recs{1}; end
clear cleaners
end
