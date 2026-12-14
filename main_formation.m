%MAIN_FORMATION  Lider drone'u izleyen surunun formasyon simulasyonu (Gazebo yapisinin aynisi).
%
%   3 drone: drone 1 lider, 2 ve 3 takipci; her drone'da bir agent
%   (formation.agentStep = Gazebo'daki C++ formation_agent node'u) ve PX4'un
%   hiz dongusu (formation.px4Plant).
%     - Lider: koseleri yayla yuvarlatilmis waypoint rotasini 2 m/s ile ucar
%     - Graf: sira (1-2-3). Liderin konumunu sadece drone 2 gorur; drone 3
%       bilgiyi drone 2'nin mesajindan, bir tur (20 ms) gec alir
%     - Takipci: hedef = komsularin formasyona gore durumlarinin ortalamasi +
%       kendi slot ofseti; PX4'e hiz setpoint'i + ivme ileri beslemesi
%     - Guvenlik: her takipci kendi hiz komutunu CBF ile suzer; lider kacmaz
%     - t = switchTime: V'den yan yana cizgiye gecis, slotlar Macar algoritmasiyla
%
%   Once konsola graf analizi yazilir (lidere baglilik, PX4 dongusuyle mod
%   basina toparlanma suresi); sonra simulasyon kosar ve formation_sim.png kaydedilir.
%
%   Denemeler (config.m, cfg.formation):
%     - graph = 'ring'       -> iki takipci de lideri gorur, toparlanma hizlanir
%     - px4Tau = 0.4         -> PX4 daha gec tepki verir; hata nasil degisir
%     - reassign = false     -> geciste yollar kesisir, CBF devreye girer
%     - leaderSpeed = 3      -> dis taraftaki takipci hiz sinirina yaklasir

clear; clc; close all;
root = fileparts(mfilename('fullpath'));
addpath(root);

cfg = config();
tic;
log = formation.simulate(cfg);
fol = log.graph.followers;
kSw = find(log.t < cfg.formation.switchTime, 1, 'last');
fprintf('simulasyon: %.0f s ucus, %.1f s hesap, CBF %d adimda devrede, komsu mesaji olmadan bekleme %d adim\n', ...
        log.t(end), toc, nnz(log.nActive), nnz(log.hold));
fprintf(['en kucuk mesafe %.2f m (Ds %.1f) | takipci hatasi: gecis oncesi maks %.2f m, son maks %.2f m | ', ...
         'liderin rotadan sapmasi maks %.2f m\n'], ...
        min(log.minDist), cfg.formation.Ds, max(log.err(fol, kSw)), max(log.err(fol, end)), ...
        max(log.err(log.leader, :)));

formation.plotResults(log, fullfile(root, 'formation_sim.png'));
save(fullfile(root, 'data', 'formation_log.mat'), 'log');
