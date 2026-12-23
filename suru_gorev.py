#!/usr/bin/env python3
"""
Suru + UGV gorevi: ana senaryonun durum makinesi. gorev.sh calistirir.

Batarya ve inis plani (gorevin basinda belli):
  Her drone'un bataryasi onceden belirlenir (rastgele %30-70, ya da --batarya ile verilir).
  Inise musait UGV sayisi kadar drone iner: bataryasi en dusuk olanlar. Herhangi bir drone
  herhangi bir UGV'ye inebilir; en dusuk batarya lider UGV'ye (a200_0000, tag 0), sonrakiler
  takipci UGV'lere (--ugvs sirasi). Takipci UGV'ye inis, lidere iniyormus gibi yapilir: hedef
  liderin GPS'i + takipcinin lidere gore ofseti; MATLAB'a liderin yolu/hizi/odometrisi,
  takipcinin tag'i verilir (ofset tag ile GPS farkindan gelir).

Inis modu (--mod):
  Iki modda da alcalma ortak: inecek drone'larin hepsi ayni anda formasyondan ayrilir ve
  alcalir. Pad'ler birbirine ~2 m: 15 m'deki bekleme noktalari UGV'lerinden disari dogru
  --gozlem-acikligi (3 m) kaydirilir (lider UGV'nin onu, takipcilerin solu/sagi), drone'lar
  birbirine yaklasmaz.
  paralel (varsayilan): her drone kendi kosullari saglaninca devredilir; inisler ayni anda
    surer. Bir inis lider UGV'yi (dolayisiyla konvoyu) durdurdugunda digerleri duran pad'e
    inebilir: devirde 'UGV hareketli' sarti baska bir inis surerken aranmaz (drone_mission
    auto_landing_min_ugv_speed -1).
  serial: inisler sira sira (en dusuk batarya once). Sirasi gelmeyenler 15 m'deki bekleme
    noktalarinda UGV'yi izleyerek bekler; bir onceki INDI olunca siradaki devredilir (UGV
    hareketli olmali: inis biten drone UGV'yi birakir, UGV yoluna devam eder).

  HAZIRLIK   yalnizca drone'lar: PX4 on-ucus kontrolleri gecti, tahmini konum dogus noktasinda
  KALKIS     takeoff: hepsi seyir irtifasina
  FORMASYON  formation: V formasyonu
  BEKLEME    formasyon havada asili; UGV'ye hedef verilmesi beklenir (RViz: Nav2 Goal ya da
             --ugv-hedef). UGV harekete gecince (> 0.3 m/s, 1 s) ->
  YAKLASMA   'ugv eskort': suru (lider) UGV'nin GPS'ine yonelir, seyir irtifasinda. Lider UGV'ye
             descend_distance (100 m) kalinca inisler baslar ->
  INISLER    her inen drone icin ayri durum: alcaliyor -> iniyor -> indi
               alcaliyor: formasyondan ayrilir ('inis <id> <ileri> <sol> <h>'), hedef UGV'nin
                 (bekleme noktasinin) 15 m ustune alcalir, GPS'ini izler (kalanlar gerekirse yeni
                 lider secer, formasyonu yeniden kurar). 15 m'de hedef UGV'nin tag'i (son 0.5 s'de
                 >= 3 tespit), UGV hareketli (paralelde: ya da baska inis suruyor), o drone'un
                 drone_mission'i ve MATLAB sunucusu hazir, (serial'de) oncekiler inmis ->
               iniyor: devir (/swarm/handover uav_<id>): drone_mission + MATLAB sunucusu iner
                 (INIS_BEKLE -> INIS_TAKIP -> SON_YAKLASMA -> KONMA -> INDI)
             hepsi indi ->
  YENI_LIDER kalan drone'larin formasyonu oturana kadar
  ESKORT     kalanlar UGV'ye seyir irtifasinda eslik eder; gorev TAMAM, CTRL+C ile biter

Takipci UGV kilidi: ilk devirden itibaren /ugv_suru/kilit true (lider UGV durunca takipciler
manevra yapmadan durur; ustlerine drone iniyor olabilir).
Gorev durumu /swarm/mission'a (RViz yazisi), batarya/inis plani /swarm/inis_plani'na yazilir.
Kayit (suru_test.py ile ayni + ugv.csv): durum.csv, olaylar.csv, ugv.csv, test.json
Cikis kodu: 0 gorev tamamlandi, 1 bir asama basarisiz / iptal.

Yalnizca plan (gorev.sh, hangi drone'lara drone_mission/MATLAB/AprilTag acilacagini bulmak icin):
  suru_gorev.py --sadece-plan --n 5 --batarya= --tohum= --ugvs="a200_0000:0:0:0;..."
"""
import argparse
import collections
import json
import math
import os
import random
import sys
import time

DATUM = (37.412173071650805, -121.998878727967, 38.0)   # baylands spherical_coordinates
T_HAZIR_GOREV = 600.0     # [s] MATLAB sunuculari 1-3 dk, 5 PX4 ~1.5 dk
T_BEKLEME = 7200.0        # [s] UGV'ye hedef verilmesi beklenir
T_YAKLASMA = 1800.0       # UGV durup yeniden hedef verilebilir; uzun tutuldu
UGV_HAREKET_SURE = 1.0    # [s] UGV bu kadar kesintisiz hareket ederse yaklasma baslar
T_UGV_INIS = 300.0
SEKILLER = {'v': 'V', 'line': 'duz cizgi (yan yana)', 'column': 'sutun (arka arkaya)', 'circle': 'daire'}
MOD_ADI = {0: 'yerde', 1: 'asili', 2: 'formasyonda', 3: 'iniyor', 4: 'eve donuyor', 5: 'drone_mission',
           6: 'inise ayrildi'}
KONUM_ARALIK = 8.0         # senaryo inis: secilen noktada drone'lar arasi [m]
KALKIS_ONAY_YUKSEKLIK = 2.0  # kalkan drone UGV'nin (pad'in) bu kadar ustunde: UGV'ye devam onayi [m]
UGV_PAD_YUKSEKLIK = 0.6      # UGV GPS yuksekliginden pad ust yuzeyine [m] (A200 + pad)
T_UGV_BEKLE = 120.0          # kalkis onayi en fazla bu kadar beklenir, sonra UGV'ler yine de devam [s]
T_EV_GOREV = 420.0           # eve donus (pad'den kalkis dahil) en fazla [s]
TAG_PENCERE = 0.5         # drone_mission auto_landing_tag_window
TAG_ADET = 3              # drone_mission auto_landing_min_detections
UGV_MIN_HIZ = 0.3         # drone_mission auto_landing_min_ugv_speed
GOZLEM_TOL = 1.0          # [m] gozlem irtifasina (UGV + 15 m) bu kadar yakinsa tag aranir
RAPOR_ARALIK = 10.0       # [s] inislerin durum satiri
T_YENI_LIDER = 120.0
BATARYA_ARALIK = (30, 70)


# ---- batarya ve inis plani (ROS'suz) ------------------------------------------------
def batarya_uret(n, metin, tohum):
    """{id: %}. metin bos degilse 'b1,b2,...' (uav_1, uav_2, ...); bossa tohumla rastgele %30-70"""
    if metin:
        v = [int(round(float(x))) for x in metin.split(',') if x.strip()]
        if len(v) != n:
            raise SystemExit(f'--batarya {len(v)} deger, n = {n}')
    else:
        rng = random.Random(tohum)
        v = [rng.randint(*BATARYA_ARALIK) for _ in range(n)]
    return {i + 1: b for i, b in enumerate(v)}


def ugv_listesi(metin):
    """'ns:tag:ileri:sol;...' -> [(ns, tag, ileri, sol)] (ileri/sol: lider UGV'nin govde frame'inde)"""
    out = []
    for parca in metin.split(';'):
        if parca.strip():
            ns, tag, f, l = parca.strip().split(':')
            out.append((ns.strip('/'), int(tag), float(f), float(l)))
    return out


def inis_plani(batarya, ugvs):
    """bataryasi en dusuk len(ugvs) drone (esitlikte kucuk numara), en dusukten baslayarak;
    i. inis -> i. UGV. [(id, batarya, ugv_ns, tag, ileri, sol)]"""
    sira = sorted(batarya, key=lambda i: (batarya[i], i))[:len(ugvs)]
    return [(k, batarya[k]) + tuple(u) for k, u in zip(sira, ugvs)]


def gozlem_noktasi(f, l, aciklik):
    """UGV'nin (ileri f, sol l) yerinden disari dogru 'aciklik' m kaydirilmis bekleme noktasi:
    lider UGV (l = 0) icin one, takipciler icin kendi tarafina (sol/sag)"""
    if aciklik <= 0.0:
        return f, l
    if abs(l) < 1e-6:
        return f + aciklik, l
    return f, l + math.copysign(aciklik, l)


def ll_to_enu(lat, lon, lat0, lon0):
    """WGS-84 lat/lon -> datum'a gore (dogu, kuzey) [m]; formation_agent::llToEnu ile ayni"""
    a = 6378137.0
    f = 1.0 / 298.257223563
    e2 = f * (2.0 - f)
    phi0 = math.radians(lat0)
    s = math.sin(phi0)
    den = 1.0 - e2 * s * s
    rm = a * (1.0 - e2) / den ** 1.5
    rn = a / math.sqrt(den)
    return math.radians(lon - lon0) * rn * math.cos(phi0), math.radians(lat - lat0) * rm


if '--sadece-plan' in sys.argv:          # gorev.sh: ROS'u yuklemeden plan
    SuruTest = object
else:
    import rclpy
    from apriltag_msgs.msg import AprilTagDetectionArray
    from geometry_msgs.msg import PointStamped, TwistStamped, Vector3
    from nav_msgs.msg import Path
    from rosgraph_msgs.msg import Clock
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import Bool, Float64, String
    from swarm_interfaces.msg import SwarmState

    from suru_test import (DURGUN_HIZ, EV_SURE, EV_TOL, FORMASYON_SURE, FORMASYON_TOL, IRTIFA_TOL, KALKIS_SURE,
                           T_EV, T_FORMASYON, T_INIS, T_KALKIS, SuruTest, norm, vec)


class Inis:
    """plandaki bir inis: hangi drone, hangi UGV'ye; ve gidisati"""

    def __init__(self, sira, k, bat, ugv, tag, f, l, aciklik=0.0):
        self.sira, self.k, self.bat, self.ugv, self.tag, self.f, self.l = sira, k, bat, ugv, tag, f, l
        self.gf, self.gl = gozlem_noktasi(f, l, aciklik)   # 15 m'de bekleme noktasi (lider UGV frame'i)
        self.tag_times = collections.deque()
        self.faz = None                  # drone_mission fazi (/landing/uav_k/phase)
        self.detay = {}                  # drone_mission'in durumu (/landing/uav_k/durum_detay, JSON)
        self.detay_t = -1.0
        self.faz_log = []                # (sim t, faz)
        self.server_ready = False
        self.durum = 'sirada'            # sirada | bekliyor (sira yuksekligi) | alcaliyor | iniyor | indi
        self.t = {}                      # ayrilma, alcalma, devir, indi -> sim t
        self.devir_bilgi = None          # (hedefe yatay, irtifa)

    def ad(self):
        return f'uav_{self.k} (%{self.bat}) -> {self.ugv} (tag {self.tag})'


class SuruGorev(SuruTest):
    def __init__(self, a):
        super().__init__(a)
        self.batarya = batarya_uret(a.n, a.batarya, a.tohum)
        self.plan = [Inis(s, *p, aciklik=a.gozlem_acikligi)
                     for s, p in enumerate(inis_plani(self.batarya, ugv_listesi(a.ugvs)))]
        self.active = list(self.ids)             # formasyondakiler (inise ayrilan cikarilir)
        self.solo = set()                        # formasyondan ayrilmis, henuz devredilmemis
        self.ugv = None                          # {'e','n','u','t'}
        self.ugv_yaw = 0.0
        self.ugv_speed = 0.0
        self.goal_sent = False
        self.goal_status = None                  # None | 'gonderildi' | 'kabul' | 'red' | 'bitti(<kod>)'
        self.kilit = False

        self.u = open(os.path.join(a.kayit, 'ugv.csv'), 'w', buffering=1)
        self.u.write('t,e,n,u,hiz\n')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(NavSatFix, a.ugv_ns + '/sensors/gps_0/fix', self.on_ugv_fix,
                                 qos_profile_sensor_data)
        # UGV hizi EKF odometrisinden: GPS'ten turetilen hiz dururken gurultuyle ~0.3 m/s gorunebiliyor
        self.create_subscription(Odometry, a.ugv_ns + '/odometry/global', self.on_ugv_odom, 10)
        for L in self.plan:
            self.create_subscription(AprilTagDetectionArray, f'/uav_{L.k}/detections',
                                     lambda m, L=L: self.on_tags(L, m), qos_profile_sensor_data)
            self.create_subscription(String, f'/landing/uav_{L.k}/phase',
                                     lambda m, L=L: self.on_mission_phase(L, m), latched)
            self.create_subscription(String, f'/landing/uav_{L.k}/durum_detay',
                                     lambda m, L=L: self.on_detay(L, m), 10)
            # engel raporu (formation_agent inise alcalirken, drone_mission iniste): insan icin
            # neden alcalmiyor, engel nerede, ne yapiyor, ne zaman devam eder (move_drone engel.hpp)
            self.create_subscription(String, f'/uav_{L.k}/engel',
                                     lambda m, L=L: self.on_engel(L, m), 10)
            self.create_subscription(Bool, f'/landing/uav_{L.k}/server_ready',
                                     lambda m, L=L: setattr(L, 'server_ready', bool(m.data)), latched)
            # UGV egimi (egim_bekci.py): inise uygun degilse drone_mission 15 m'de bekler; burada bildirilir
            self.create_subscription(Bool, f'/{L.ugv}/inis_uygun',
                                     lambda m, L=L: self.on_ugv_uygun(L, m), latched)
            # UGV formasyonu calisirken degisebilir (RViz 'UGV Formasyon' paneli): takipci UGV'ye
            # inecek drone'un hedefi o aracin aldigi yere (<ns>/formasyon_slotu, kalici) gore
            if L.ugv != a.ugv_ns.strip('/'):
                self.create_subscription(PointStamped, f'/{L.ugv}/formasyon_slotu',
                                         lambda m, L=L: self.on_ugv_slot(L, m), latched)
        self.handover_pub = self.create_publisher(String, '/swarm/handover', 10)
        self.kilit_pub = self.create_publisher(Bool, '/ugv_suru/kilit', latched)
        self.kilit_pub.publish(Bool(data=False))
        self.plan_pub = self.create_publisher(String, '/swarm/inis_plani', latched)
        self.nav = ActionClient(self, NavigateToPose, a.ugv_ns + '/navigate_to_pose')
        self.ugv_goal = tuple(float(v) for v in a.ugv_hedef.split(',')) if a.ugv_hedef else None
        self.mission_pub = self.create_publisher(String, '/swarm/mission', 10)
        self.create_timer(1.0, self.publish_status)
        # elle yonetim (RViz 'Suru Gorev' paneli): /suru_gorev/komut -> kalkis | dur | devam | inis | eve_don
        # UGV'ler: IMU acilari (egim_bekci /<ns>/imu_aci), kalkista bekletme
        self.ugv_aci = {}                        # ns -> (roll, pitch, yaw) [derece]
        self.ugv_egim = {}                       # ns -> toplam egim [derece] (egim_bekci /<ns>/egim, ortalamali)
        for ns, _tag, _f, _l in ugv_listesi(a.ugvs):
            self.create_subscription(Float64, f'/{ns}/egim', lambda m, ns=ns: self.ugv_egim.__setitem__(
                ns, m.data), 10)
            self.create_subscription(Vector3, f'/{ns}/imu_aci', lambda m, ns=ns: self.ugv_aci.__setitem__(
                ns, (m.x, m.y, m.z)), 10)
        self.ugv_bekle = None                    # kalkista UGV'ler bekliyor: {'t': baslangic, 'k': [drone id]}
        self.ugv_dur_pub = self.create_publisher(TwistStamped, a.ugv_ns + '/joy_teleop/cmd_vel', 10)
        self.son_yol_hedef = None                # Nav2'nin son yolunun ucu (x, y, yaw): UGV birakilinca yeniden
        self.create_subscription(Path, a.ugv_ns + '/plan', self.on_nav_plan, 10)
        self.create_timer(0.05, self.ugv_dur_yayinla)
        # ROS kesfi /clock yayincisini kacirabiliyor (cok surec ayni anda): gelmezse 5 s'de bir yeniden abone
        self.saat_sub = None
        self.create_timer(5.0, self.saat_kontrol)
        self.kalkis_istendi = not a.manuel
        self.engeller = {}                       # id -> (yatay|asagi, mesafe, alttaki nesne yuksekligi): formation_agent
        self.sekil = a.shape.lower()
        self.duraklatildi = False
        self.inis_zorla = False
        self.hazirlik_bad = []
        self.satirlar = collections.deque(maxlen=12)
        self.create_subscription(String, '/suru_gorev/komut', self.on_komut, 10)
        self.durum_pub = self.create_publisher(String, '/suru_gorev/durum', latched)
        self.drone_cmd_pub = self.create_publisher(String, '/drone_command', 10)   # drone_mission'lar
        self.create_timer(1.0, self.publish_durum)
        # iniş senaryosu: RViz 'Publish Point' (/clicked_point, map = ortak ENU) -> drone'lar 40 m'de oraya
        self.konum = {}                          # id -> (x, y, z) hedef
        self.konumda = False
        if a.senaryo == 'inis':
            # RViz (Nav2 rviz_launch) a200_0000 namespace'inde: '/clicked_point' -> '/a200_0000/clicked_point'
            for tp in ('/clicked_point', a.ugv_ns.rstrip('/') + '/clicked_point'):
                self.create_subscription(PointStamped, tp, self.on_nokta, 10)
        # ozet: asama basina her drone'un yatay yolu ve en yuksek hizi
        self.odo = {}                            # (asama, id) -> [yol, maks hiz, son (x, y)]
        self.cur_leader = a.leader               # suru lideri (lider secimiyle degisir)
        self.completed = False
        self.summary_text = None
        hedef = f'({self.ugv_goal[0]:g}, {self.ugv_goal[1]:g}) otomatik' if self.ugv_goal else "RViz'den (Nav2 Goal)"
        self.say(f'gorev: UGV hedefi {hedef}')
        self.say('bataryalar: ' + ', '.join(f'uav_{i} %{b}' for i, b in self.batarya.items())
                 + (f' (tohum {a.tohum})' if not a.batarya and a.tohum is not None else ''))
        self.say(f'inise musait UGV: {len(ugv_listesi(a.ugvs))} -> {len(self.plan)} drone inecek, '
                 + ('AYNI ANDA (paralel):' if a.paralel else 'serial: hepsi birlikte alcalir, sirayla iner '
                                                             '(en dusuk batarya once):'))
        for L in self.plan:
            self.say(f'  {L.sira + 1}. {L.ad()}: UGV lidere gore (ileri {L.f:g}, sol {L.l:g}) m, '
                     f'{a.observe_height:g} m\'de bekleme noktasi (ileri {L.gf:g}, sol {L.gl:g}) m')
        self.publish_plan()

    # ---- abonelikler --------------------------------------------------------------
    def on_ugv_fix(self, m):
        if m.status.status < 0 or self.sim is None:
            return
        e, n = ll_to_enu(m.latitude, m.longitude, DATUM[0], DATUM[1])
        self.ugv = {'e': e, 'n': n, 'u': m.altitude - DATUM[2], 't': self.sim}
        self.u.write(f'{self.sim:.3f},{e:.3f},{n:.3f},{self.ugv["u"]:.3f},{self.ugv_speed:.3f}\n')

    def on_ugv_odom(self, m):
        self.ugv_speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        q = m.pose.pose.orientation
        self.ugv_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def on_tags(self, L, m):
        # yalnizca hedef UGV'nin tag'i: buyuk (ID) ya da ortasindaki kucuk (ID + 100)
        if self.sim is not None and any(d.id in (L.tag, L.tag + 100) for d in m.detections):
            L.tag_times.append(self.sim)
            while L.tag_times and self.sim - L.tag_times[0] > TAG_PENCERE:
                L.tag_times.popleft()

    def on_ugv_slot(self, L, m):
        f, l = m.point.x, m.point.y
        if abs(f - L.f) < 1e-3 and abs(l - L.l) < 1e-3:
            return
        L.f, L.l = f, l
        L.gf, L.gl = gozlem_noktasi(f, l, self.a.gozlem_acikligi)
        self.say(f'{L.ugv} formasyonda yer degistirdi: lidere gore (ileri {f:g}, sol {l:g}) m; '
                 f'uav_{L.k} hedefi guncellendi')
        self.ev.write(f'{self.sim or 0.0:.3f},ugv_formasyon,{L.ugv} {f:g} {l:g}\n')
        if L.durum == 'alcaliyor':                 # ayrilmis, henuz devredilmemis: agent'in hedefini yenile
            self.send(f'inis {L.k} {L.gf:g} {L.gl:g} {self.a.observe_height:g}')

    def recent_tags(self, L):
        return sum(1 for t in L.tag_times if self.sim - t <= TAG_PENCERE)

    def on_ugv_uygun(self, L, m):
        if m.data == getattr(L, 'ugv_uygun', True):
            return
        L.ugv_uygun = m.data
        self.ev.write(f'{self.sim or 0.0:.3f},ugv_egim,{L.ugv} {"uygun" if m.data else "egimli"}\n')
        if L.durum == 'indi':                     # inmis drone'u etkilemez
            return
        self.say(f'{L.ugv} ' + ('yeniden inise uygun' if m.data else
                                f'COK EGIMLI: inise uygun degil, uav_{L.k} 15 m\'de bekleyecek'))

    def on_mission_phase(self, L, m):
        if m.data == L.faz:
            return
        L.faz = m.data
        L.faz_log.append((self.sim, m.data))
        self.ev.write(f'{self.sim or 0.0:.3f},drone_mission_uav_{L.k},{m.data}\n')
        if L.durum == 'indi' and m.data != 'INDI':
            # drone_mission inisi geri aldi (konduktan sonra UGV'nin kendi GPS'ine gore pad'de degil): yeniden iniyor
            L.durum = 'iniyor'
            L.t.pop('indi', None)
            L.t['devir'] = self.sim
            self.publish_plan()
            self.say(f'uav_{L.k} INIS GERI ALINDI ({m.data}): drone {L.ugv}\'nin ustunde degil, yeniden deneniyor'
                     + (' (gorev tamam sayilmisti)' if self.completed else ''))
            return
        if L.durum == 'iniyor':
            self.say(f'uav_{L.k} drone_mission: {m.data}')

    def on_state(self, m):
        super().on_state(m)
        if self.phase in ('KALKIS', 'FORMASYON', 'BEKLEME', 'YAKLASMA', 'INISLER', 'YENI_LIDER',
                          'ESKORT', 'EVE_DONUS', 'INIS'):
            key = (self.phase, m.id)
            o = self.odo.setdefault(key, [0.0, 0.0, (m.p.x, m.p.y)])
            o[0] += math.hypot(m.p.x - o[2][0], m.p.y - o[2][1])
            o[1] = max(o[1], math.hypot(m.v.x, m.v.y))
            o[2] = (m.p.x, m.p.y)

    def on_event(self, m):
        super().on_event(m)
        parts = m.data.split()
        if len(parts) >= 3 and parts[1] == 'yeni_lider':
            self.cur_leader = int(parts[2])
            self.say(f'suru yeni liderini secti: uav_{self.cur_leader}')
        if len(parts) >= 2 and parts[1] in ('engel', 'engel_yok') and parts[0].startswith('uav_'):
            k = int(parts[0][4:])
            if parts[1] == 'engel':
                mes = float(parts[2]) if len(parts) > 2 else float('nan')
                tur = parts[3] if len(parts) > 3 else 'asagi'
                yuk = float(parts[4]) if len(parts) > 4 else float('nan')
                self.engeller[k] = (tur, mes, yuk)
                self.say(f'uav_{k} ENGEL ({"yatayda" if tur == "yatay" else "altinda"} {mes:.1f} m'
                         + (f', zeminden {yuk:.1f} m yuksek' if tur == 'asagi' and yuk == yuk else '') + '): '
                         + ('engele dogru gidilmiyor, yukseliyor' if tur == 'yatay' else 'alcalma durdu, hedefe yatayda devam'))
            else:
                if self.engeller.pop(k, None) is not None:
                    self.say(f'uav_{k} engel gecildi: alcalmaya devam')
        if len(parts) >= 2 and parts[1] == 'ugv_near':
            k = int(parts[0][4:])
            for L in self.plan:
                if L.k == k and 'alcalma' not in L.t:
                    L.t['alcalma'] = self.sim
                    self.say(f'uav_{k} alcaliyor: hedefine {float(parts[2]):.0f} m kala, {self.last[k].p.z:.1f} m irtifadan')

    def target_of(self, L):
        """bekleme noktasi (yatay): lider UGV'nin GPS'i + UGV'nin yonune gore (ileri, sol)"""
        c, s = math.cos(self.ugv_yaw), math.sin(self.ugv_yaw)
        return self.ugv['e'] + c * L.gf - s * L.gl, self.ugv['n'] + s * L.gf + c * L.gl

    def ugv_dist(self):
        L = self.last.get(self.cur_leader)
        if L is None or self.ugv is None:
            return float('nan')
        return math.hypot(self.ugv['e'] - L.p.x, self.ugv['n'] - L.p.y)

    def publish_plan(self):
        """RViz (suru_rviz.py): 'bataryalar|inisler' -> '1:45,2:62,...|3:a200_0000:durum,...'"""
        b = ','.join(f'{i}:{v}' for i, v in self.batarya.items())
        p = ','.join(f'{L.k}:{L.ugv}:{L.durum}' for L in self.plan)
        self.plan_pub.publish(String(data=f'{b}|{p}'))

    def publish_status(self):
        if self.phase is None or self.cur_leader not in self.last:
            return
        Ld = self.last[self.cur_leader]
        d = self.ugv_dist()
        inis = ', '.join(f'uav_{L.k}->{L.ugv[-1]} {L.faz if L.durum == "iniyor" else L.durum}' for L in self.plan)
        txt = {'HAZIRLIK': 'HAZIRLIK: drone\'lar hazirlaniyor',
               'KALKIS': f'KALKIS: {self.a.altitude:g} m\'ye',
               'FORMASYON': 'FORMASYON: V',
               'BEKLEME': "BEKLEME: UGV'ye hedef verin (RViz: Nav2 Goal)",
               'YAKLASMA': "DURUM 1: UGV'ye yaklasma",
               'INISLER': f'INISLER: {inis}',
               'YENI_LIDER': f'YENI LIDER: uav_{self.cur_leader}, formasyon kuruluyor',
               'ESKORT': f'ESKORT: lider uav_{self.cur_leader}, UGV\'ye eslik',
               'EVE_DONUS': ('EVE DONUS: suru toplaniyor (herkes formasyona oturuyor)'
                             if getattr(self, 'eve_suru', False) and getattr(self, 'eve_asama', '') == 'topla' else
                             'EVE DONUS: suru formasyonda eve gidiyor' if getattr(self, 'eve_suru', False) else
                             'EVE DONUS'),
               'INIS': 'INIS: kalkis noktalarina',
               'ACIL_INIS': 'ACIL INIS'}.get(self.phase, self.phase)
        if d == d:
            txt += f" | UGV'ye {d:.0f} m"
        txt += f' | lider {Ld.p.z:.0f} m, {math.hypot(Ld.v.x, Ld.v.y):.1f} m/s | UGV {self.ugv_speed:.1f} m/s'
        self.mission_pub.publish(String(data=txt))

    # ---- SuruTest'ten farklar -----------------------------------------------------------
    def step(self):
        """Mesaj tazeligi yalnizca havadakiler icin: devredilen drone UGV'nin ustunde disarm iken
        PX4 konumu ara ara gecersiz olabiliyor, agent'i o an durum yayinlamaz."""
        if self.result is not None:
            return
        now = time.monotonic()
        # yerde motorlari kapali drone'un agent'i durumu ara ara yayinlamaz: kopukluk sayilmaz
        lost = [i for i in self.active + sorted(self.solo) if (i not in self.seen or now - self.seen[i] >= 1.0)
                and not (i in self.last and not self.last[i].armed)]
        if self.phase != 'HAZIRLIK' and lost:
            return self.fail(f'uav_{lost} mesaj gelmiyor (agent ya da PX4 kapandi mi?)')
        if self.duraklatildi:                    # 'dur': asama ilerlemez, sure islemez
            self.phase_wall += 0.1
            return
        self.katilanlari_izle()
        getattr(self, 'phase_' + self.phase)()

    def follower_errors(self):
        """yatay slot hatasi (guncel lidere gore): formasyondakiler seyir irtifasinda"""
        err = {}
        for i in self.active:
            if i == self.cur_leader:
                continue
            m = self.last[i]
            pl = self.at(self.cur_leader, self.stamp(m))
            err[i] = math.hypot(m.xi.x - pl[0], m.xi.y - pl[1])
        return err

    # ---- UGV hedefi ----------------------------------------------------------------
    def send_ugv_goal(self):
        x, y, yaw = self.ugv_goal
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x = x
        g.pose.pose.position.y = y
        g.pose.pose.orientation.z = math.sin(math.radians(yaw) / 2.0)
        g.pose.pose.orientation.w = math.cos(math.radians(yaw) / 2.0)
        self.goal_sent = True
        self.goal_status = 'gonderildi'
        self.ev.write(f'{self.sim or 0.0:.3f},ugv,hedef {x:g} {y:g} {yaw:g}\n')
        self.nav.send_goal_async(g).add_done_callback(self.on_goal_response)

    def on_goal_response(self, fut):
        h = fut.result()
        if not h.accepted:
            self.goal_status = 'red'
            return
        self.goal_status = 'kabul'
        h.get_result_async().add_done_callback(
            lambda f: setattr(self, 'goal_status', f'bitti({f.result().status})'))

    # ---- inisler -------------------------------------------------------------------
    def start_landing(self, L, height):
        """L.k formasyondan ayrilir (ya da zaten ayriksa hedef yuksekligi degisir)"""
        self.send(f'inis {L.k} {L.gf:g} {L.gl:g} {height:g}')
        if 'ayrilma' not in L.t:
            L.t['ayrilma'] = self.sim
            self.active = [i for i in self.active if i != L.k]
            self.solo.add(L.k)
        L.durum = 'alcaliyor' if height <= self.a.observe_height else 'bekliyor'
        self.publish_plan()

    def lander_ready(self, L):
        """inis icin gerekenler (bu drone'un drone_mission'i ve MATLAB sunucusu)"""
        bad = []
        if self.ugv is None or self.sim - self.ugv['t'] > 3.0:
            bad.append('UGV GPS yok')
        if L.faz != 'SURU_BEKLE':
            bad.append(f'uav_{L.k} drone_mission suru modunda degil ({L.faz})')
        if not L.server_ready:
            bad.append(f'uav_{L.k} MATLAB inis sunucusu hazir degil')
        return bad

    def handover(self, L):
        msg = String(data=f'uav_{L.k}')
        for _ in range(3):                        # tek mesaj kaybolmasin; ikisi de tekrari yok sayar
            self.handover_pub.publish(msg)
        L.t['devir'] = self.sim
        L.durum = 'iniyor'
        self.solo.discard(L.k)
        self.ev.write(f'{self.sim:.3f},devir,uav_{L.k} -> {L.ugv}\n')
        if not self.kilit:                        # takipci UGV'ler lider durunca manevra yapmasin
            self.kilit = True
            self.kilit_pub.publish(Bool(data=True))
        self.publish_plan()

    # ---- durumlar -------------------------------------------------------------------
    def phase_HAZIRLIK(self):
        bad = self.not_ready() if self.sim is not None else ['/clock yok']
        # Kalkis, acilisin agir kismi (MATLAB isinmasi, kameralar) bitince: yogun yuk altinda kalkista
        # Gazebo/PX4 takilip 'Accel TIMEOUT' -> PX4 inis yapiyordu. Inecek drone'larin MATLAB sunuculari ve
        # drone_mission'lari hazir olmali.
        for L in self.plan:
            if not L.server_ready:
                bad.append(f'uav_{L.k} MATLAB sunucusu isiniyor')
            if L.faz != 'SURU_BEKLE':
                bad.append(f'uav_{L.k} drone_mission hazir degil ({L.faz})')
        self.hazirlik_bad = bad
        if not bad and not self.kalkis_istendi:
            self.say_once('kalkis_bekle', "drone'lar hazir: kalkis icin RViz 'Suru Gorev' panelinden 'Kalkis'")
            self.phase_wall = time.monotonic()          # komut beklenirken sure islemez
            return
        if self.held(not bad, 3.0):
            self.ground = {i: self.p(i) for i in self.ids}
            self.say('drone\'lar hazir: ' + ', '.join(f'uav_{i} ({p[0]:.1f}, {p[1]:.1f})' for i, p in self.ground.items()))
            self.say(f'takeoff: offboard + arm, {self.a.altitude:g} m\'ye cikiliyor')
            self.send('takeoff')
            return self.enter('KALKIS')
        if bad and time.monotonic() - self.phase_wall > self.next_report + 15.0:
            self.next_report = time.monotonic() - self.phase_wall
            self.say('bekleniyor: ' + '; '.join(bad))
        if self.timed_out(T_HAZIR_GOREV):
            self.fail('hazir olmayan: ' + '; '.join(bad))

    def phase_KALKIS(self):
        if self.a.senaryo != 'inis':
            return super().phase_KALKIS()
        ok = all(m.armed and m.offboard and abs(m.p.z - self.a.altitude) < IRTIFA_TOL
                 and norm(vec(m.v)) < DURGUN_HIZ for m in self.last.values())
        if self.held(ok, KALKIS_SURE):
            self.say(f"hepsi {self.a.altitude:g} m'de HAZIR ({self.elapsed():.0f} s). RViz'de 'Publish Point' ile "
                     f"haritada bir nokta secin: drone'lar {self.a.konum_irtifa:g} m'de oraya gider; varinca "
                     "'Inisi baslat'.")
            self.next_report = 0.0
            return self.enter('HAZIR')
        if self.timed_out(T_KALKIS):
            self.fail('kalkis tamamlanmadi')

    def phase_HAZIR(self):
        """senaryo inis: kalkis irtifasinda (40 m) bekler; nokta secilince KONUM, 'inis' ile INISLER"""
        self.phase_wall = time.monotonic()            # kullanici beklenirken zaman asimi yok

    def on_nokta(self, m):
        if self.phase not in ('HAZIR', 'KONUM') or self.duraklatildi:
            return self.say(f"nokta yok sayildi: drone'lar havada beklerken secilir (simdi {self.phase})")
        x, y = m.point.x, m.point.y
        # dogus sirasina (x) gore dizili hedefler: yollar kesismez; aralarinda KONUM_ARALIK m
        ids = sorted(self.ids, key=lambda i: self.last[i].p.x)
        d = KONUM_ARALIK
        self.konum = {}
        for j, i in enumerate(ids):
            self.konum[i] = (x + (j - (len(ids) - 1) / 2.0) * d, y, self.ugv_u() + self.a.konum_irtifa)
            self.send(f'git {i} {self.konum[i][0]:.2f} {self.konum[i][1]:.2f} {self.konum[i][2]:.2f}')
        self.konumda = False
        self.say(f"nokta ({x:.1f}, {y:.1f}): drone'lar once {self.a.konum_irtifa:g} m'ye cikip oraya gidiyor "
                 f"(UGV'ye {math.hypot(x - (self.ugv['e'] if self.ugv else 0.0), y - (self.ugv['n'] if self.ugv else 0.0)):.0f} m)")
        self.enter('KONUM')

    def ugv_u(self):
        return self.ugv['u'] if self.ugv is not None else 0.0

    def phase_KONUM(self):
        self.phase_wall = time.monotonic()
        ok = all(math.dist((self.last[i].p.x, self.last[i].p.y, self.last[i].p.z), self.konum[i]) < 2.0
                 for i in self.konum)
        if ok and not self.konumda:
            self.konumda = True
            self.say(f"drone'lar secilen noktada ({self.a.konum_irtifa:g} m). 'Inisi baslat' ile UGV'lere yonelip inerler.")

    def baslat_inisler(self):
        """senaryo inis: her drone UGV'sinin bekleme noktasina GPS ile yonelir, yaklasinca 15 m'ye alcalir, tag
        okununca devir -> MATLAB ile inis (gorev ile ayni zincir)"""
        if self.ugv_goal and not getattr(self, 'ugv_hedef_gonderildi', False):
            self.ugv_hedef_gonderildi = True
            self.send_ugv_goal()
        # 'Baslangica don' icin: inisler basladigi andaki konumlar
        self.baslangic = {L.k: (self.last[L.k].p.x, self.last[L.k].p.y, self.last[L.k].p.z) for L in self.plan
                          if L.k in self.last}
        self.say("INISLER BASLIYOR: " + ', '.join(f'uav_{L.k} -> {L.ugv}' for L in self.plan)
                 + f": UGV'lere GPS ile yoneliyor, {self.a.descend_distance:g} m kala {self.a.observe_height:g} m'ye "
                 "alcalip tag'i arayacak")
        for L in self.plan:
            self.start_landing(L, self.a.observe_height)
        self.next_report = 0.0
        self.enter('INISLER')

    def phase_FORMASYON(self):
        err = self.follower_errors()
        ok = (all(self.last[i].mode == SwarmState.MODE_FORMATION for i in self.ids)
              and max(err.values()) < FORMASYON_TOL
              and all(norm(vec(m.v)) < DURGUN_HIZ for m in self.last.values()))
        self.track_distance()
        if self.held(ok, FORMASYON_SURE):
            self.say(f'formasyon oturdu ({self.elapsed():.0f} s). BEKLEME: suru havada asili, '
                     + ("UGV'ye otomatik hedef gonderiliyor" if self.ugv_goal else
                        "UGV'ye RViz'den hedef verin ('Nav2 Goal' araci)"))
            if self.ugv_goal:
                self.send_ugv_goal()
            self.next_report = 0.0
            return self.enter('BEKLEME')
        if self.timed_out(T_FORMASYON):
            self.fail('formasyon oturmadi: ' + ', '.join(f'uav_{i} {v:.2f} m' for i, v in err.items()))

    def phase_BEKLEME(self):
        moving = self.ugv is not None and self.sim - self.ugv['t'] < 3.0 and self.ugv_speed > UGV_MIN_HIZ
        if self.held(moving, UGV_HAREKET_SURE):
            self.say(f"UGV harekete gecti ({self.ugv_speed:.1f} m/s). DURUM 1: suru UGV'nin GPS'ine yoneliyor "
                     f"(UGV'ye {self.ugv_dist():.0f} m), seyir irtifasinda")
            self.send('ugv eskort')
            self.next_report = 0.0
            return self.enter('YAKLASMA')
        if time.monotonic() - self.phase_wall > self.next_report + 20.0:
            self.next_report = time.monotonic() - self.phase_wall
            bad = [b for L in self.plan for b in self.lander_ready(L)]
            self.say("havada bekleniyor: UGV'ye RViz'den hedef verin | UGV'ye "
                     f"{self.ugv_dist():.0f} m | inis icin " + ('hazir' if not bad else 'bekleniyor: ' + '; '.join(bad)))
        if self.timed_out(T_BEKLEME):
            self.fail("UGV'ye hedef verilmedi")

    def phase_YAKLASMA(self):
        dist = self.ugv_dist()
        Ld = self.last[self.cur_leader]
        if self.elapsed() >= self.next_report:
            self.next_report += 10.0
            err = self.follower_errors()
            self.say(f"yaklasma {self.elapsed():3.0f} s: UGV'ye {dist:5.1f} m, lider uav_{self.cur_leader} "
                     f'{math.hypot(Ld.v.x, Ld.v.y):.1f} m/s, UGV {self.ugv_speed:.1f} m/s | takipci hatasi '
                     + ' / '.join(f'{v:.2f}' for v in err.values()) + ' m')
        if not self.plan:
            self.completed = True
            self.say('inis plani bos (UGV yok). === GOREV TAMAM === (suru UGV\'ye eslik ediyor)')
            return self.enter('ESKORT')
        if (dist == dist and dist < self.a.descend_distance) or self.inis_zorla:
            self.say(f"suru UGV'ye {dist:.0f} m: INISLER BASLIYOR ({self.a.mod}). "
                     + ', '.join(f'uav_{L.k} -> {L.ugv}' for L in self.plan) + ': formasyondan ayrilip '
                     f'UGV\'nin {self.a.observe_height:g} m ustune alcaliyor'
                     + ('' if self.a.paralel else '; sirayla inecekler'))
            for L in self.plan:
                self.start_landing(L, self.a.observe_height)
            self.next_report = 0.0
            return self.enter('INISLER')
        if self.goal_status == 'red':
            self.fail('UGV Nav2 hedefi reddetti')
        elif self.timed_out(T_YAKLASMA):
            self.fail(f"UGV'ye yaklasma tamamlanmadi (UGV'ye {dist:.0f} m)")

    def landing_active(self, L):
        """baska bir inis devredilmis ve suruyor mu (UGV onun icin durmus olabilir)"""
        return any(o is not L and o.durum == 'iniyor' for o in self.plan)

    def phase_INISLER(self):
        for L in self.plan:
            if L.durum == 'alcaliyor':
                self.lander_wait(L)
            elif L.durum == 'iniyor':
                self.lander_landing(L)
            if self.result is not None or self.phase != 'INISLER':
                return
        if self.elapsed() >= self.next_report:
            self.next_report += RAPOR_ARALIK
            self.say('inisler: ' + ' | '.join(self.lander_line(L) for L in self.plan)
                     + f' | UGV {self.ugv_speed:.1f} m/s')
        if all(L.durum in ('indi', 'basarisiz', 'katildi', 'katiliyor') for L in self.plan):
            self.say(f'butun inisler tamam ({len(self.plan)} drone). Kalan suru: '
                     + (', '.join(f'uav_{i}' for i in self.active) or 'yok'))
            return self.done() if not self.active else self.enter('YENI_LIDER')
        if self.goal_status == 'red':
            self.fail('UGV Nav2 hedefi reddetti')

    def on_detay(self, L, m):
        try:
            L.detay = json.loads(m.data)
            L.detay_t = time.monotonic()
        except ValueError:
            pass

    def on_engel(self, L, m):
        try:
            r = json.loads(m.data)
        except ValueError:
            return
        if (getattr(L, 'engel_rapor', None) is not None and time.monotonic() - L.engel_t < 1.0
                and r.get('t', 0.0) < L.engel_rapor.get('t', 0.0)):
            return                                # iki kaynak ust uste: yeni olan kazanir
        onceki = self.engel_raporu(L)
        L.engel_rapor = r
        L.engel_t = time.monotonic()
        simdi = self.engel_raporu(L)
        # gorev gunlugu: durum degisince bir kez (formation_agent'inkiler /swarm/event ile zaten yaziliyor)
        if 'drone_mission' in r.get('kaynak', ''):
            if simdi and (not onceki or onceki['baslik'] != simdi['baslik']):
                self.say(f"uav_{L.k} {simdi['baslik']}: " + ' '.join(simdi['nedenler'][:1]) + f" {simdi['yapilan']}")
            elif onceki and not simdi:
                self.say(f'uav_{L.k}: engel / bekleme nedeni kalmadi, inise devam')

    def engel_raporu(self, L):
        """son engel raporu (2 s'den tazeyse ve bir neden varsa): baslik, nedenler, yapilan, devam"""
        r = getattr(L, 'engel_rapor', None)
        if not r or not r.get('var') or time.monotonic() - getattr(L, 'engel_t', 0.0) > 2.0:
            return None
        return {'baslik': r.get('baslik', ''), 'nedenler': [e.get('cumle', '') for e in r.get('engeller', [])],
                'yapilan': r.get('yapilan', ''), 'devam': r.get('devam', ''), 'kaynak': r.get('kaynak', '')}

    def lander_aciklama(self, L):
        """panel: bu inen drone su an ne yapiyor / neyi bekliyor"""
        if L.durum in ('iniyor', 'indi', 'basarisiz') and L.detay and time.monotonic() - L.detay_t < 3.0:
            return L.detay.get('aciklama', '')
        if L.durum in ('iniyor', 'indi', 'basarisiz'):
            return f'drone_mission: {L.faz} (ayrinti gelmiyor)'
        m = self.last.get(L.k)
        if L.durum == 'katiliyor':
            return (f"UGV'den kalkiyor: z {m.p.z:.1f} m (hedef {self.a.altitude:g} m), arm {'var' if m.armed else 'yok'}"
                    if m is not None else "UGV'den kalkiyor")
        if L.durum == 'katildi':
            if m is None:
                return 'suruye katildi'
            return {SwarmState.MODE_FORMATION: f'suruyle ucuyor (formasyon, slota {m.target_err:.1f} m)',
                    SwarmState.MODE_HOVER: f'havada bekliyor / noktaya gidiyor ({m.target_err:.1f} m)'}.get(
                        m.mode, f'suruye katildi (mod {m.mode})')
        if m is None or self.ugv is None:
            return 'konum / UGV GPS bekleniyor'
        if L.durum == 'plan':
            return 'suruyle ucuyor; inisler baslayinca ayrilacak'
        if L.durum == 'iptal':
            return 'inis iptal (eve donus)'
        hx, hy = self.target_of(L)
        dh = math.hypot(hx - m.p.x, hy - m.p.y)
        hedef_z = self.ugv['u'] + self.a.observe_height
        if L.k in self.engeller:
            tur, mes, yuk = self.engeller[L.k]
            if tur == 'yatay':
                return (f'ENGEL (agac?): yatayda {mes:.1f} m: engele dogru gidilmiyor, yukseliyor '
                        f'(z {m.p.z:.1f} m, noktaya {dh:.0f} m)')
            return (f'ENGEL (agac?): altinda {mes:.1f} m\'de zeminden {yuk:.1f} m yuksek nesne: alcalmiyor, '
                    f'hedefe yatayda gidiyor (z {m.p.z:.1f} m, hedef {self.a.observe_height:g} m, noktaya {dh:.0f} m)')
        tags = self.recent_tags(L)
        if abs(m.p.z - hedef_z) >= GOZLEM_TOL:
            return (f'UGV\'ye GPS ile yoneliyor: bekleme noktasina {dh:.0f} m, z {m.p.z:.1f} m '
                    f'(hedef {self.a.observe_height:g} m, {self.a.descend_distance:g} m kala alcalir); tag {tags}/{TAG_ADET}')
        bek = []
        if tags < TAG_ADET:
            bek.append(f'tag {tags}/{TAG_ADET} tespit')
        bek += self.lander_ready(L)
        return (f'{self.a.observe_height:g} m\'de, noktaya {dh:.1f} m; devir icin bekleniyor: ' + '; '.join(bek)
                if bek else 'devrediliyor')

    def lander_line(self, L):
        if L.durum == 'iniyor':
            return f'uav_{L.k}->{L.ugv}: {L.faz}'
        if L.durum != 'alcaliyor':
            return f'uav_{L.k}->{L.ugv}: {L.durum}'
        m = self.last[L.k]
        hx, hy = self.target_of(L)
        return (f'uav_{L.k}->{L.ugv}: alcaliyor z {m.p.z:4.1f} m, noktaya {math.hypot(hx - m.p.x, hy - m.p.y):4.1f} m, '
                f'tag{L.tag} {self.recent_tags(L)}')

    def lander_wait(self, L):
        """alcaliyor: 15 m'de tag + hazirlik -> devir"""
        m = self.last[L.k]
        hx, hy = self.target_of(L)
        dh = math.hypot(hx - m.p.x, hy - m.p.y)
        lowered = abs(m.p.z - (self.ugv['u'] + self.a.observe_height)) < GOZLEM_TOL
        tags = self.recent_tags(L)
        moving = self.ugv_speed > UGV_MIN_HIZ
        ugv_ok = True                    # UGV hareket etmese de: tag gorulunce iner (MATLAB duran UGV'ye de planlar)
        bad = self.lander_ready(L)
        onceki = [o for o in self.plan[:L.sira] if o.durum not in ('indi', 'basarisiz', 'katildi', 'katiliyor')]   # serial: once bunlar bitmeli
        if not self.a.paralel and onceki:
            if lowered and tags >= TAG_ADET:
                self.say_once(f'sira_{L.k}', f'uav_{L.k} 15 m\'de hazir, sirasini bekliyor '
                                             f'(once uav_{onceki[0].k} inecek)')
            if self.sim - L.t['ayrilma'] > T_YAKLASMA:
                self.fail(f'uav_{L.k} sirasi gelmedi (uav_{onceki[0].k}: {onceki[0].durum})')
            return
        if lowered and tags >= TAG_ADET and ugv_ok and not bad:
            L.devir_bilgi = (dh, m.p.z)
            self.say(f'TAG {L.tag} GORULDU (uav_{L.k}, son {TAG_PENCERE:g} s\'de {tags} tespit), UGV {self.ugv_speed:.2f} m/s'
                     + ('' if moving else ' (UGV duruyor)')
                     + f': uav_{L.k} drone_mission\'a devrediliyor -> {L.ugv}')
            self.handover(L)
            return
        if lowered and tags >= TAG_ADET and not bad and not ugv_ok:
            self.say_once(f'ugv_duruyor_{L.k}', f"uav_{L.k} hazir ama UGV duruyor: inis icin RViz'den yeni hedef verin")
        if lowered and tags >= TAG_ADET and bad:
            self.say_once(f'hazir_degil_{L.k}', f'uav_{L.k} tag\'i goruyor ama inis icin bekleniyor: ' + '; '.join(bad))
        if self.sim - L.t['ayrilma'] > T_YAKLASMA:
            self.fail(f'uav_{L.k} inise hazirlanamadi ({L.ugv}\'ye {dh:.0f} m, z {m.p.z:.1f} m, tag {tags})')

    def lander_landing(self, L):
        """iniyor: drone_mission INDI'yi bekle; sirali modda siradakini indir"""
        if L.faz == 'INIS_BASARISIZ':
            L.t['basarisiz'] = self.sim
            L.durum = 'basarisiz'
            self.publish_plan()
            self.say(f'uav_{L.k} INIS BASARISIZ ({L.ugv}): yeniden denemeler bitti, drone UGV\'nin ustunde bekliyor')
            return
        if L.faz == 'INDI':
            L.t['indi'] = self.sim
            L.durum = 'indi'
            self.publish_plan()
            self.say(f'INIS TAMAM: uav_{L.k} {L.ugv}\'ye indi (devirden {self.sim - L.t["devir"]:.0f} s)')
            nxt = self.plan[L.sira + 1] if L.sira + 1 < len(self.plan) else None
            if nxt and not self.a.paralel:
                self.say(f'sira {nxt.ad()}\'de: UGV yeniden hareket edince devredilecek')
            return
        if self.sim - L.t['devir'] > 3.0 and L.faz == 'SURU_BEKLE':
            return self.fail(f'uav_{L.k} drone_mission devri almadi (hala SURU_BEKLE)')
        if self.sim - L.t['devir'] > T_UGV_INIS:       # drone_mission basarili olana kadar yeniden dener: gorev bitmez
            self.say_once(f'uzun_inis_{L.k}', f'uav_{L.k} {T_UGV_INIS:.0f} s\'dir inemedi (drone_mission: {L.faz}); '
                          'yeniden denemeye devam ediyor')

    def say(self, text):
        super().say(text)
        if hasattr(self, 'satirlar'):
            self.satirlar.append(f'[{time.monotonic() - self.wall0:6.1f} s] {text}')

    def drone_cmd(self, L, komut):
        """devredilmis (drone_mission'daki) inen drone'a komut: 'ugv_ust' | 'otonom_inis'"""
        self.drone_cmd_pub.publish(String(data=f'{komut} uav_{L.k}'))

    # ---- elle yonetim (RViz 'Suru Gorev' paneli) ---------------------------------------
    def on_komut(self, m):
        k = m.data.strip().lower()
        havada = self.phase not in ('HAZIRLIK',) and self.result is None
        if k == 'kalkis':
            if self.phase != 'HAZIRLIK':
                return self.say('kalkis: suru zaten kalkti')
            self.kalkis_istendi = True
            self.say('KOMUT kalkis: drone\'lar hazir olunca kalkacak' + ('' if not self.hazirlik_bad else
                     ' (bekleniyor: ' + '; '.join(self.hazirlik_bad) + ')'))
        elif k == 'dur':
            if not havada or self.duraklatildi:
                return self.say('dur: yok sayildi (' + ('zaten duraklatildi' if self.duraklatildi else 'suru havada degil') + ')')
            self.duraklatildi = True
            self.send('hold')
            for L in self.plan:
                if L.durum == 'iniyor' and L.faz not in ('INDI', 'INIS_BASARISIZ'):
                    self.drone_cmd(L, 'ugv_ust')
            self.say(f'KOMUT dur ({self.phase}): suru oldugu yerde asili; inen drone\'lar inisi birakip UGV\'nin ustune donuyor')
        elif k == 'devam':
            if not self.duraklatildi:
                return self.say('devam: suru duraklatilmamis')
            self.duraklatildi = False
            self.resume_phase()
        elif k == 'inis' and self.yeniden_inis_adaylari():
            if self.duraklatildi:
                return self.say('inis: suru duraklatildi; once devam')
            self.yeniden_inis()
        elif k == 'inis' and self.a.senaryo == 'inis':
            # once secilen noktaya gidilmeli; inis ancak oraya varinca baslar
            if self.phase == 'KONUM' and self.konumda and not self.duraklatildi:
                self.baslat_inisler()
            elif self.phase == 'HAZIR':
                self.say("inis: once RViz 'Publish Point' ile haritada nokta secin; drone'lar oraya varinca baslatilabilir")
            elif self.phase == 'KONUM':
                self.say("inis: drone'lar henuz secilen noktaya varmadi; varinca baslatilabilir")
            else:
                self.say(f'inis: simdi baslatilamaz ({self.phase})')
        elif k == 'inis':
            if self.phase != 'YAKLASMA' or self.duraklatildi:
                return self.say(f'inis: yalnizca YAKLASMA\'da (simdi {self.phase}' + (', duraklatildi' if self.duraklatildi else '') + ')')
            self.inis_zorla = True
            self.say('KOMUT inis: inisler UGV mesafesi beklenmeden basliyor')
        elif k.startswith('kalk ') or k == 'kalk':
            try:
                ids = [int(x) for x in k.split()[1:]]
            except ValueError:
                return self.say("kalk: 'kalk <id> [id ...]' bekleniyor")
            self.kalk_katil(ids)
        elif k.startswith('sekil'):
            ad = k.split()[1] if len(k.split()) > 1 else ''
            if ad not in SEKILLER:
                return self.say(f"sekil: '{ad}' bilinmiyor ({', '.join(SEKILLER)})")
            self.sekil = ad
            self.send(f'shape {ad}')
            self.say(f'KOMUT sekil: suru formasyonu -> {SEKILLER[ad]}')
        elif k == 'geri_don':
            if not self.donus_hazir():
                return self.say("geri_don: yalnizca iniş senaryosunda, butun inisler bitince (indi / basarisiz)")
            self.geri_don()
        elif k == 'eve_don':
            if not havada or self.phase in ('EVE_DONUS', 'INIS'):
                return self.say('eve_don: yok sayildi')
            self.eve_don()
        else:
            self.say(f"bilinmeyen komut '{m.data}' (kalkis, dur, devam, inis, eve_don)")

    def senaryo_ipucu(self):
        if self.a.senaryo != 'inis':
            return ''
        if self.phase == 'HAZIR':
            return "RViz 'Publish Point' ile haritada nokta secin: drone'lar oraya gidecek"
        if self.phase == 'KONUM' and not self.konumda:
            uz = [math.dist((self.last[i].p.x, self.last[i].p.y, self.last[i].p.z), self.konum[i])
                  for i in self.konum if i in self.last]
            return f"drone'lar secilen noktaya gidiyor (en uzak {max(uz):.0f} m); varinca 'Inisi baslat' acilir" if uz else ''
        if self.phase == 'KONUM':
            return "secilen noktadalar: 'Inisi baslat' (ya da yeni nokta secin)"
        return ''

    def ugv_tablosu(self):
        """panel: her UGV'nin IMU acilari, inise uygunlugu, eslesen drone'u, kalkis beklemesi"""
        out = []
        bekleyen = set(self.ugv_bekle['k']) if self.ugv_bekle else set()
        for ns, tag, _f, _l in ugv_listesi(self.a.ugvs):
            r, p, y = self.ugv_aci.get(ns, (None, None, None))
            L = next((o for o in self.plan if o.ugv == ns), None)
            durum = ''
            if self.ugv_bekle is not None:
                onay = sum(1 for o in self.plan if o.k in bekleyen and o.t.get('ugv_onay'))
                durum = f'kalkis icin bekliyor ({onay}/{len(bekleyen)} onay)'
            out.append({'ugv': ns, 'tag': tag, 'roll': r, 'pitch': p, 'yaw': y, 'egim': self.ugv_egim.get(ns),
                        'uygun': getattr(L, 'ugv_uygun', True) if L else True,
                        'drone': f'uav_{L.k}' if L else '-', 'durum': durum})
        return out

    def lander_engeller(self, L):
        """panel 'Engel' sutunu: bu inen drone'un inisini su an engelleyen / degistiren durumlar"""
        rapor = self.engel_raporu(L)
        if rapor:
            return [rapor['baslik'] + ': ' + n for n in rapor['nedenler']] or [rapor['baslik']]
        if L.durum in ('iniyor', 'indi', 'basarisiz') and L.detay and time.monotonic() - L.detay_t < 3.0:
            return L.detay.get('engeller', [])
        e = []
        if L.k in self.engeller:
            tur, mes, yuk = self.engeller[L.k]
            e.append(f'yatayda engel {mes:.1f} m: yukseliyor' if tur == 'yatay' else
                     f'altinda engel var ({mes:.1f} m, zeminden {yuk:.1f} m yuksek): irtifa korunuyor')
        if not getattr(L, 'ugv_uygun', True):
            e.append('landing pad egimli (UGV egimi > 10 derece): inis bekletiliyor')
        return e

    def suru_tablosu(self):
        """panel: her drone'un rolu, modu, lidere uzakligi, slot hatasi, irtifasi, engel durumu"""
        out = []
        Ld = self.last.get(self.cur_leader)
        inen = {L.k: L for L in self.plan}
        for i in self.ids:
            m = self.last.get(i)
            if m is None:
                out.append({'uav': i, 'rol': '-', 'mod': 'veri yok'})
                continue
            if i == self.cur_leader and i in self.active:
                rol = 'lider'
            elif i in self.active:
                rol = 'takipci'
            elif i in inen:
                rol = 'inen (' + inen[i].durum + ')'
            else:
                rol = '-'
            mes = (math.dist((m.p.x, m.p.y, m.p.z), (Ld.p.x, Ld.p.y, Ld.p.z))
                   if Ld is not None and i != self.cur_leader else None)
            e = self.engeller.get(i)
            out.append({'uav': i, 'rol': rol, 'mod': MOD_ADI.get(m.mode, str(m.mode)),
                        'lidere': mes, 'slot_hata': m.target_err if m.mode == SwarmState.MODE_FORMATION else None,
                        'z': m.p.z - (self.ugv['u'] if self.ugv else 0.0),
                        'engel': (f'{"yatay" if e[0] == "yatay" else "altinda"} {e[1]:.1f} m' if e else '')})
        return out

    def inmis(self):
        """UGV'ye inmis (ya da inisi basarisiz kalip yerde olan) ve yeniden kalkabilecek drone'lar"""
        return [L for L in self.plan if L.durum in ('indi', 'basarisiz')]

    def kalk_katil(self, ids):
        """secilen inmis drone'lar UGV'den kalkip suruye katilir: drone_mission birakir, formation_agent devralir,
        takeoff <id>; irtifaya varinca 'katil <id>' (formasyondaki suru varsa ona katilir, yoksa yerinde bekler)"""
        if self.result is not None:
            return self.say('kalk: gorev bitti (basarisiz); yeniden baslatin')
        secilen = [L for L in self.inmis() if L.k in ids]
        if not secilen:
            return self.say('kalk: secilenler arasinda inmis drone yok (' + ', '.join(f'uav_{i}' for i in ids) + ')')
        for L in secilen:
            self.drone_cmd(L, 'birak')
            self.send(f'devral {L.k}')
            L.durum = 'katiliyor'
            L.t = {'katil_istek': time.monotonic()}
            L.detay = {}
            if L.k not in self.active:
                self.active.append(L.k)
        self.publish_plan()
        # UGV'ler yollarinda bekler: kalkan drone'lar UGV'lerinin 2 m ustune cikip onay verince devam
        onceki = self.ugv_bekle['k'] if self.ugv_bekle else []
        self.ugv_bekle = {'t': time.monotonic(), 'k': onceki + [L.k for L in secilen if L.k not in onceki],
                          'kilit_once': self.kilit}
        if not self.kilit:
            self.kilit = True
            self.kilit_pub.publish(Bool(data=True))
        self.say('KOMUT kalk: ' + ', '.join(f'uav_{L.k}' for L in secilen) + ' UGV\'den kalkip suruye katilacak; '
                 "UGV'ler kalkis icin yollarinda bekliyor (drone'lar 2 m yukseldikce onay verir)")

    def saat_kontrol(self):
        if self.sim is not None:
            return
        if self.saat_sub is not None:
            self.destroy_subscription(self.saat_sub)
        self.saat_sub = self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.say('/clock gelmiyor: abonelik yeniden kuruldu (ROS kesfi kacirmis olabilir)')

    def on_nav_plan(self, m):
        if len(m.poses) >= 2:
            a, b = m.poses[-2].pose.position, m.poses[-1].pose.position
            self.son_yol_hedef = (b.x, b.y, math.atan2(b.y - a.y, b.x - a.x))

    def ugv_dur_yayinla(self):
        """UGV'ler kalkis icin beklerken lider UGV'ye surekli sifir hiz (joystick kanali Nav2'den oncelikli;
        takipciler lider durup kilit acikken bekler)"""
        if self.ugv_bekle is None:
            return
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        self.ugv_dur_pub.publish(m)

    def kalkis_onaylari(self):
        """kalkan drone'lar UGV'lerinin 2 m ustunde mi (drone GPS'li konum - UGV GPS yuksekligi)"""
        if self.ugv_bekle is None:
            return
        onay, bek = [], []
        for k in self.ugv_bekle['k']:
            L = next((o for o in self.plan if o.k == k), None)
            m = self.last.get(k)
            ust = (m.p.z - self.ugv_u() - UGV_PAD_YUKSEKLIK) if m is not None else -1.0
            if L is not None and (L.t.get('ugv_onay') or (m is not None and m.armed and ust >= KALKIS_ONAY_YUKSEKLIK)):
                if not L.t.get('ugv_onay'):
                    L.t['ugv_onay'] = time.monotonic()
                    self.say(f'uav_{k} {L.ugv}\'nin {ust:.1f} m ustunde: {L.ugv}\'ye devam onayi')
                onay.append(k)
            else:
                bek.append(f'uav_{k} ({ust:.1f} m)' if m is not None else f'uav_{k}')
        zaman = time.monotonic() - self.ugv_bekle['t'] > T_UGV_BEKLE
        if not bek or zaman:
            self.say(("UGV'ler devam ediyor: kalkan drone'larin hepsi onay verdi (" + ', '.join(f'uav_{k}' for k in onay) + ')')
                     if not bek else f"UGV'ler {T_UGV_BEKLE:.0f} s beklendi, onay vermeyen: {', '.join(bek)}; yine de devam")
            kilit_once = self.ugv_bekle['kilit_once']
            self.ugv_bekle = None
            if not kilit_once and self.kilit:
                self.kilit = False
                self.kilit_pub.publish(Bool(data=False))
            self.ugv_hedefe_devam()

    def ugv_hedefe_devam(self):
        """UGV durdurulunca Nav2 hedefi ilerleme yok diye iptal olabilir: son hedef yeniden gonderilir"""
        hedef = self.ugv_goal or self.son_yol_hedef
        if hedef is None:
            return self.say("UGV hedefi bilinmiyor: gerekirse RViz'den yeniden 'Nav2 Goal' verin")
        x, y = hedef[0], hedef[1]
        yaw = hedef[2] if self.ugv_goal is None else math.radians(hedef[2])
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        self.nav.send_goal_async(g).add_done_callback(self.on_goal_response)
        self.say(f'UGV hedefi yeniden gonderildi ({x:.1f}, {y:.1f})')

    def katilanlari_izle(self):
        """her adimda: katilmakta olan drone'larin kalkisi ve suruye katilmasi"""
        self.kalkis_onaylari()
        for L in self.plan:
            if L.durum != 'katiliyor':
                continue
            m = self.last.get(L.k)
            bekleme = time.monotonic() - L.t['katil_istek']
            # devral islensin (2 s) ve UGV dursun (en fazla 10 s): hareket eden aractan kalkilmaz
            if 'takeoff' not in L.t and bekleme > 2.0 and (self.ugv_speed < 0.1 or bekleme > 10.0):
                L.t['takeoff'] = time.monotonic()
                self.send(f'takeoff {L.k}')               # devral islendikten sonra
            elif 'takeoff' in L.t and m is not None and m.armed and abs(m.p.z - self.a.altitude) < 2.0:
                suru = [i for i in self.active if i != L.k and i in self.last
                        and self.last[i].mode == SwarmState.MODE_FORMATION]
                if suru:
                    self.send(f'katil {L.k}')
                    self.say(f'uav_{L.k} {self.a.altitude:g} m\'de: suruye katiliyor (lider uav_{self.cur_leader})')
                elif getattr(self, 'baslangic', None) and L.k in self.baslangic:
                    x, y, z = self.baslangic[L.k]
                    self.send(f'git {L.k} {x:.2f} {y:.2f} {z:.2f}')
                    self.say(f'uav_{L.k} {self.a.altitude:g} m\'de: formasyonda suru yok, inislerin basladigi noktaya gidiyor')
                else:
                    self.say(f'uav_{L.k} {self.a.altitude:g} m\'de: formasyonda suru yok, oldugu yerde bekliyor')
                L.durum = 'katildi'
                self.publish_plan()
            elif 'takeoff' in L.t and time.monotonic() - L.t['takeoff'] > 120.0 and not L.t.get('uyari'):
                L.t['uyari'] = True
                self.say(f'uav_{L.k} 120 s\'dir kalkamadi (arm {m.armed if m else "?"}; UGV hareket ederken arm gecikebilir)')

    def yeniden_inis_adaylari(self):
        """inip yeniden suruye katilmis, havada seyir irtifasinda olan plan drone'lari (inis yeniden baslatilabilir)"""
        if self.result is not None or self.phase not in ('ESKORT', 'YENI_LIDER'):
            return []
        return [L for L in self.plan if L.durum == 'katildi' and L.k in self.last and self.last[L.k].armed
                and self.last[L.k].mode in (SwarmState.MODE_FORMATION, SwarmState.MODE_HOVER)
                and abs(self.last[L.k].p.z - self.a.altitude) < 3.0]

    def yeniden_inis(self):
        """suruye yeniden katilmis drone'lar UGV'lerine yeniden iner (ilk inislerle ayni zincir)"""
        adaylar = self.yeniden_inis_adaylari()
        for L in adaylar:
            L.durum = 'sirada'
            L.t = {}
            L.tag_times = collections.deque()
            L.devir_bilgi = None
            L.detay = {}
            for a in [a for a in vars(self) if a.startswith('_said_') and a.endswith(f'_{L.k}')]:
                delattr(self, a)                         # say_once mesajlari yeniden gorunsun
        self.completed = False
        self.say('KOMUT inis: ' + ', '.join(f'uav_{L.k} -> {L.ugv}' for L in adaylar)
                 + f' yeniden iniyor: UGV\'lere GPS ile yoneliyor, {self.a.descend_distance:g} m kala '
                 f'{self.a.observe_height:g} m\'ye alcalip tag\'i arayacak')
        for L in adaylar:
            self.start_landing(L, self.a.observe_height)
        self.next_report = 0.0
        self.enter('INISLER')

    def donus_hazir(self):
        return (self.a.senaryo == 'inis' and getattr(self, 'baslangic', None) and self.result is None
                and self.phase not in ('DONUS_KALKIS', 'KONUM', 'HAZIR')
                and all(L.durum in ('indi', 'basarisiz') for L in self.plan))

    def geri_don(self):
        """senaryo inis: inen drone'lar UGV'lerden kalkip inislerin basladigi noktaya (40 m) doner; oradan
        'Inisi baslat' ile yeniden inilir"""
        for L in self.plan:
            self.drone_cmd(L, 'birak')               # drone_mission PX4'u birakir
            self.send(f'devral {L.k}')               # formation_agent geri alir
            L.durum = 'plan'
            L.t = {}
            L.tag_times = collections.deque() if isinstance(L.tag_times, collections.deque) else []
            L.devir_bilgi = None
            L.detay = {}
        self.active = [L.k for L in self.plan]
        self.solo = set()
        self.completed = False
        self.duraklatildi = False
        self.donus_takeoff = time.monotonic() + 2.0   # devral islensin, sonra takeoff
        self.publish_plan()
        self.say("KOMUT geri_don: drone'lar UGV'lerden kalkip inislerin basladigi noktaya "
                 f"({self.a.altitude:g} m) donuyor")
        self.next_report = 0.0
        self.enter('DONUS_KALKIS')

    def phase_DONUS_KALKIS(self):
        if self.donus_takeoff and time.monotonic() > self.donus_takeoff:
            self.donus_takeoff = None
            self.send('takeoff')
        ok = all(self.last[i].armed and self.last[i].offboard and abs(self.last[i].p.z - self.a.altitude) < 2.0
                 for i in self.active if i in self.last)
        if self.donus_takeoff is None and ok:
            self.konum = dict(self.baslangic)
            for i, (x, y, z) in self.konum.items():
                self.send(f'git {i} {x:.2f} {y:.2f} {z:.2f}')
            self.konumda = False
            self.say(f"hepsi {self.a.altitude:g} m'de: baslangic noktalarina gidiliyor")
            return self.enter('KONUM')
        if time.monotonic() - self.phase_wall > self.next_report + 15.0:
            self.next_report = time.monotonic() - self.phase_wall
            bek = [f'uav_{i} (arm {m.armed}, offboard {m.offboard}, z {m.p.z:.1f})'
                   for i in self.active for m in [self.last.get(i)] if m is not None
                   and not (m.armed and m.offboard and abs(m.p.z - self.a.altitude) < 2.0)]
            self.say('donus: kalkis bekleniyor: ' + '; '.join(bek)
                     + ' (UGV hareket ederken arm gecikebilir)')

    def eve_don(self):
        """butun drone'lar islerini birakir. Formasyonda suru varsa iki asama: TOPLA: suru bulundugu yerde durur
        ('suru_bekle'), suru disindakiler (inen, pad'deki, ayrilan) kalkip suruye katilir, herkes slotuna oturur;
        DON: suru birlikte formasyonda eve doner ('home suru': lider kalkis noktasinin ustune) ve formasyon
        seklini bozmadan iner. Formasyonda kimse yoksa her biri kendi dogus noktasina."""
        suru = [i for i in self.active if i in self.last and self.last[i].armed
                and self.last[i].mode == SwarmState.MODE_FORMATION]
        if not suru:
            return self.eve_don_tek()
        self.duraklatildi = False
        self.eve_suru = True
        self.eve_katil = {}                              # k -> {'pad', 'takeoff', 'git', 'katil'}
        for i in self.ids:
            if i in suru:
                continue
            L = next((o for o in self.plan if o.k == i), None)
            m = self.last.get(i)
            if L is not None and L.durum in ('iniyor', 'indi', 'basarisiz', 'katiliyor'):
                self.drone_cmd(L, 'birak')               # drone_mission PX4'u birakir
                self.send(f'devral {L.k}')               # formation_agent geri alir
            pad = (L is not None and L.durum in ('indi', 'basarisiz')) or m is None or not m.armed
            self.eve_katil[i] = {'pad': pad, 'takeoff': None, 'git': None, 'katil': 0.0}
        for L in self.plan:
            L.durum = 'iptal'
        self.active = list(self.ids)
        self.solo = set()
        self.eve_t0 = time.monotonic()
        self.eve_son_home = time.monotonic()
        self.eve_evde_t = None
        self.eve_asama = 'topla'                         # topla: herkes suruye otursun | don: eve birlikte
        self.eve_don_t = None
        pad = [k for k, j in self.eve_katil.items() if j['pad']]
        if pad:                                          # UGV'ler kalkis icin bekler (2 m onayi)
            self.ugv_bekle = {'t': time.monotonic(), 'k': list(pad), 'kilit_once': self.kilit}
            for L in self.plan:
                L.t.pop('ugv_onay', None)
            if not self.kilit:
                self.kilit = True
                self.kilit_pub.publish(Bool(data=True))
        self.send('suru_bekle')                          # suru yerinde durur; herkes katilinca 'home suru'
        self.publish_plan()
        katil = [k for k in self.eve_katil]
        self.say("KOMUT eve_don: suru (" + ', '.join(f'uav_{i}' for i in suru) + ") bulundugu yerde duruyor"
                 + (f"; {', '.join(f'uav_{k}' for k in katil)} islerini birakip suruye katiliyor"
                    + (f" (UGV'deki {', '.join(f'uav_{k}' for k in pad)} once kalkacak)" if pad else '') if katil else '')
                 + ". Herkes formasyona oturunca birlikte liderin kalkis noktasina donup formasyon seklinde inecekler")
        self.next_report = 0.0
        self.enter('EVE_DONUS')

    def eve_don_tek(self):
        """formasyonda suru yok: her drone kendi dogus noktasina doner ve iner"""
        self.duraklatildi = False
        self.eve_suru = False
        pad = []
        for L in self.plan:
            if L.durum in ('iniyor', 'indi', 'basarisiz', 'katiliyor'):
                self.drone_cmd(L, 'birak')               # drone_mission PX4'u birakir
                self.send(f'devral {L.k}')               # formation_agent geri alir
            m = self.last.get(L.k)
            if L.durum in ('indi', 'basarisiz') or (m is not None and not m.armed):
                pad.append(L.k)                          # yerde (pad'de): once kalkis
            L.durum = 'iptal'
        self.active = list(self.ids)
        self.solo = set()
        self.eve_pad = {k: None for k in pad}            # k -> takeoff gonderilme ani
        self.eve_t0 = time.monotonic()
        self.eve_son_home = 0.0
        if pad:                                          # UGV'ler kalkis icin bekler (2 m onayi)
            self.ugv_bekle = {'t': time.monotonic(), 'k': list(pad), 'kilit_once': self.kilit}
            for L in self.plan:
                L.t.pop('ugv_onay', None)
            if not self.kilit:
                self.kilit = True
                self.kilit_pub.publish(Bool(data=True))
        self.send('home')
        self.publish_plan()
        self.say("KOMUT eve_don: butun drone'lar islerini birakip dogus noktalarina donuyor"
                 + (f" (UGV'deki {', '.join(f'uav_{k}' for k in pad)} once kalkacak)" if pad else ''))
        self.next_report = 0.0
        self.enter('EVE_DONUS')

    def resume_phase(self):
        """dur'dan sonra: bulunulan asamanin komutlari yeniden gonderilir"""
        ph = self.phase
        if ph == 'KALKIS':
            self.send('takeoff')
        elif ph in ('FORMASYON', 'BEKLEME'):
            self.send('formation')
        elif ph in ('YAKLASMA', 'INISLER', 'YENI_LIDER', 'ESKORT'):
            self.send('formation')
            self.send('ugv eskort')
            for L in self.plan:
                if L.durum in ('alcaliyor', 'bekliyor'):
                    self.send(f'inis {L.k} {L.gf:g} {L.gl:g} {self.a.observe_height:g}')
                elif L.durum == 'iniyor' and L.faz not in ('INDI', 'INIS_BASARISIZ'):
                    self.drone_cmd(L, 'otonom_inis')
        elif ph == 'EVE_DONUS' and getattr(self, 'eve_suru', False):
            self.send('formation')
            self.send('suru_bekle' if self.eve_asama == 'topla' else 'home suru')
        elif ph == 'EVE_DONUS':
            self.send('home')
        elif ph == 'KONUM':
            for i, (x, y, z) in self.konum.items():
                self.send(f'git {i} {x:.2f} {y:.2f} {z:.2f}')
        self.say(f'KOMUT devam: {ph} asamasina devam ediliyor')

    def publish_durum(self):
        L0 = self.last.get(self.cur_leader)
        d = {'faz': self.phase, 'duraklatildi': self.duraklatildi,
             'kalkis_bekleniyor': self.phase == 'HAZIRLIK' and not self.kalkis_istendi,
             'hazir': self.phase == 'HAZIRLIK' and not self.hazirlik_bad,
             'bekleniyor': self.hazirlik_bad if self.phase == 'HAZIRLIK' else [],
             'sure': time.monotonic() - self.wall0, 'lider': self.cur_leader,
             'ugv_mesafe': self.ugv_dist() if (L0 is not None and self.ugv is not None) else -1.0,
             'ugv_hiz': self.ugv_speed,
             'inisler': [{'uav': L.k, 'ugv': L.ugv, 'durum': L.durum, 'faz': L.faz or '-',
                          'aciklama': self.lander_aciklama(L),
                          'engeller': self.lander_engeller(L),
                          'engel_rapor': self.engel_raporu(L),
                          'tag': (L.detay.get('tag', '-') if L.durum in ('iniyor', 'indi') else
                                  ('goruluyor' if self.recent_tags(L) else '-')),
                          'irtifa': (L.detay.get('irtifa') if L.durum in ('iniyor', 'indi') and L.detay else
                                     (self.last[L.k].p.z - (self.ugv['u'] if self.ugv else 0.0)
                                      if L.k in self.last else None)),
                          'deneme': L.detay.get('deneme', 0), 'deneme_max': L.detay.get('deneme_max', 0)}
                         for L in self.plan],
             'satirlar': list(self.satirlar),
             'senaryo': self.a.senaryo,
             'donus_hazir': bool(self.donus_hazir()),
             'sekil': self.sekil,
             'ugvler': self.ugv_tablosu(),
             'suru': self.suru_tablosu(),
             'inmis': [{'uav': L.k, 'ugv': L.ugv, 'durum': L.durum} for L in self.inmis()],
             'inis_hazir': (not self.duraklatildi and self.result is None
                            and ((self.a.senaryo != 'inis' and self.phase == 'YAKLASMA')
                                 or (self.a.senaryo == 'inis' and self.phase == 'KONUM' and self.konumda)
                                 or bool(self.yeniden_inis_adaylari()))),
             'ipucu': self.senaryo_ipucu(),
             'sonuc': '' if self.result is None else str(self.result)}
        if d['ugv_mesafe'] != d['ugv_mesafe']:
            d['ugv_mesafe'] = -1.0
        self.durum_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def say_once(self, key, text):
        if getattr(self, '_said_' + key, False):
            return
        setattr(self, '_said_' + key, True)
        self.say(text)

    def done(self):
        self.completed = True
        self.say('=== GOREV TAMAM === (CTRL+C ile bitir)')
        self.summary_text = self.summary()
        self.next_report = 0.0
        return self.enter('ESKORT')

    def phase_YENI_LIDER(self):
        for L in self.plan:                       # geri alinan inisler
            if L.durum == 'iniyor':
                self.lander_landing(L)
        act = [self.last[i] for i in self.active]
        ok = (self.cur_leader in self.active
              and all(m.leader_id == self.cur_leader for m in act)
              and all(m.target_err < 1.0 for m in act if m.id != self.cur_leader))
        if self.held(ok, 3.0) and all(L.durum in ('indi', 'basarisiz', 'katildi', 'katiliyor') for L in self.plan):
            err = self.follower_errors()
            self.say(f'kalanlarin formasyonu oturdu: lider uav_{self.cur_leader}'
                     + (', slot hatalari ' + ' / '.join(f'uav_{i} {v:.2f}' for i, v in err.items()) + ' m' if err else ''))
            return self.done()
        if not ok and self.timed_out(T_YENI_LIDER):      # formasyon tamam, geri alinan inis bekleniyorsa sure yok
            self.fail('yeni formasyon kurulamadi: ' + ', '.join(
                f'uav_{m.id} lider {m.leader_id} hata {m.target_err:.1f} m' for m in act))

    def phase_ESKORT(self):
        for L in self.plan:                       # geri alinan inisler (drone UGV'nin ustunde degildi)
            if L.durum == 'iniyor':
                self.lander_landing(L)
        if self.active and self.elapsed() >= self.next_report:
            self.next_report += 30.0
            err = self.follower_errors()
            self.say(f"eskort: lider uav_{self.cur_leader}, UGV'ye {self.ugv_dist():.0f} m, UGV {self.ugv_speed:.1f} m/s"
                     + (' | takipci hatasi ' + ' / '.join(f'{v:.2f}' for v in err.values()) + ' m' if err else ''))

    def phase_EVE_DONUS(self):
        if getattr(self, 'eve_suru', False):
            return self.eve_suru_adim()
        simdi = time.monotonic()
        # pad'deki drone'lar: devral islensin (2 s) ve UGV dursun (en fazla 10 s), sonra kalkis
        for k, t in getattr(self, 'eve_pad', {}).items():
            if t is None and simdi - self.eve_t0 > 2.0 and (self.ugv_speed < 0.1 or simdi - self.eve_t0 > 10.0):
                self.eve_pad[k] = simdi
                self.send(f'takeoff {k}')
        # 'home' yerine ulasmayanlara (devir sonrasi, kalkistan sonra) 3 s'de bir yinelenir
        if simdi - getattr(self, 'eve_son_home', 0.0) > 3.0 and any(
                self.last[i].armed and self.last[i].mode != SwarmState.MODE_HOME for i in self.active if i in self.last):
            self.eve_son_home = simdi
            self.send('home')
        act = [self.last[i] for i in self.active if i in self.last]
        ok = (all(m.mode == SwarmState.MODE_HOME for m in act)
              and all(m.target_err < EV_TOL and norm(vec(m.v)) < DURGUN_HIZ for m in act))
        if self.held(ok, EV_SURE):
            self.say(f'hepsi kalkis noktasinin ustunde ({self.elapsed():.0f} s). land: dikey iniyorlar')
            self.send('land')
            return self.enter('INIS')
        if self.timed_out(T_EV_GOREV):              # UGV'den kalkis + uzak dogus noktasi icin uzun
            self.fail('eve donus tamamlanmadi: ' + ', '.join(
                f'uav_{i} ({self.last[i].target_err:.1f} m)' for i in self.active if self.last[i].target_err >= EV_TOL))

    def eve_topla(self, act, lider, simdi):
        """eve donus 1. asama: suru yerinde bekler; herkes formasyonda ve slotuna oturunca (3 s) eve birlikte"""
        hepsi_formasyonda = (bool(act) and len(lider) == 1
                             and all(m.armed and m.mode == SwarmState.MODE_FORMATION for m in act))
        oturdu = hepsi_formasyonda and all(m.target_err < 1.0 and norm(vec(m.v)) < 2 * DURGUN_HIZ
                                          for m in act if m.leader_id != m.id)
        if self.elapsed() >= self.next_report:
            self.next_report += RAPOR_ARALIK
            self.say('eve donus (suru toplaniyor): ' + ' | '.join(
                f'uav_{m.id} {MOD_ADI.get(m.mode, m.mode)}'
                + ('' if m.leader_id == m.id or m.mode != SwarmState.MODE_FORMATION else f' slot {m.target_err:.1f} m')
                for m in act))
        sure = simdi - self.eve_t0
        # yedek: 3 dk'da oturmadiysa formasyondakilerle yola cik (geride kalan 'katil' ile yetisir)
        if self.held(oturdu, 3.0) or (sure > 180.0 and hepsi_formasyonda) or sure > 300.0:
            disari = [m.id for m in act if m.mode != SwarmState.MODE_FORMATION]
            self.say(f'suru toplandi ({sure:.0f} s): herkes formasyonda, birlikte liderin kalkis noktasina donuluyor'
                     if oturdu else
                     f'suru {sure:.0f} s\'dir tam oturmadi'
                     + (f" (formasyonda degil: {', '.join(f'uav_{i}' for i in disari)})" if disari else '')
                     + ': yine de eve donuluyor')
            self.eve_asama = 'don'
            self.eve_don_t = simdi
            self.eve_son_home = simdi
            self.next_report = self.elapsed()
            self.send('home suru')

    def eve_suru_adim(self):
        """suru halinde eve donus: disaridakiler suruye katilir; hepsi formasyonda ve lider evinin ustunde
        durunca 'land' (herkes bulundugu yerde dikey: formasyon sekli korunur)"""
        simdi = time.monotonic()
        alt = self.a.altitude
        for k, j in self.eve_katil.items():
            m = self.last.get(k)
            if m is None or m.mode == SwarmState.MODE_FORMATION:
                continue
            if j['pad']:                                 # devral islensin (2 s), UGV dursun (en fazla 10 s)
                if j['takeoff'] is None and simdi - self.eve_t0 > 2.0 and (self.ugv_speed < 0.1 or simdi - self.eve_t0 > 10.0):
                    j['takeoff'] = simdi
                    self.send(f'takeoff {k}')
                    continue
                hazir = j['takeoff'] is not None and m.armed and abs(m.p.z - alt) < 2.0
            else:                                        # havada: once yerinde seyir irtifasina, sonra katil
                if simdi - self.eve_t0 < 1.0:
                    continue
                if abs(m.p.z - alt) >= 2.0 and j['git'] is None:
                    j['git'] = simdi
                    self.send(f'git {k} {m.p.x:.2f} {m.p.y:.2f} {alt:.2f}')
                hazir = m.armed and abs(m.p.z - alt) < 2.0
            if hazir and simdi - j['katil'] > 3.0:
                j['katil'] = simdi
                self.send(f'katil {k}')
        act = [self.last[i] for i in self.active if i in self.last]
        lider = [m for m in act if m.leader_id == m.id]
        if self.eve_asama == 'topla':
            return self.eve_topla(act, lider, simdi)
        if simdi - self.eve_son_home > 3.0:              # lider degisimi: tekrari yok sayilir
            self.eve_son_home = simdi
            self.send('home suru')
        ok = (bool(act) and len(lider) == 1
              and all(m.armed and m.mode == SwarmState.MODE_FORMATION for m in act)
              and all(m.target_err < (1.0 if m.leader_id == m.id else 0.5) and norm(vec(m.v)) < DURGUN_HIZ for m in act))
        if self.elapsed() >= self.next_report:
            self.next_report += RAPOR_ARALIK
            self.say('eve donus (suru): ' + ' | '.join(
                f'uav_{m.id} {MOD_ADI.get(m.mode, m.mode)} {"lider evine" if m.leader_id == m.id else "slot"} '
                f'{m.target_err:.1f} m' for m in act))
        # yedek: lider evin ustunde durup 30 s gectiyse ve herkes formasyonda, slotuna 3 m'den yakinsa yine in
        # (takipci slot hatasi 0.5 m'nin altina inmeyip suru evin ustunde sonsuza kadar bekliyordu)
        lider_evde = (len(lider) == 1 and lider[0].target_err < 1.0 and norm(vec(lider[0].v)) < DURGUN_HIZ
                      and all(m.armed and m.mode == SwarmState.MODE_FORMATION for m in act))
        if not lider_evde:
            self.eve_evde_t = None
        elif getattr(self, 'eve_evde_t', None) is None:
            self.eve_evde_t = simdi
        yedek = (lider_evde and simdi - self.eve_evde_t > 30.0
                 and all(m.target_err < 3.0 for m in act if m.leader_id != m.id))
        if self.held(ok, EV_SURE) or yedek:
            if yedek and not ok:
                self.say('takipciler 30 s\'dir slotlarina oturmadi (' + ', '.join(
                    f'uav_{m.id} {m.target_err:.1f} m' for m in act if m.leader_id != m.id) + '); yine de iniliyor')
            self.say(f'suru liderin kalkis noktasinin ustunde, formasyonda ({self.elapsed():.0f} s). '
                     'land: formasyon seklinde dikey iniyorlar')
            self.send('land')
            return self.enter('INIS')
        if simdi - self.eve_don_t > T_EV_GOREV:
            self.fail('suru halinde eve donus tamamlanmadi: ' + ', '.join(
                f'uav_{m.id} ({MOD_ADI.get(m.mode, m.mode)}, {m.target_err:.1f} m)' for m in act))

    def phase_INIS(self):
        if all(not self.last[i].armed for i in self.active):
            self.say(f'hepsi indi ve motorlar durdu ({self.elapsed():.0f} s)')
            self.times['BITIS'] = self.sim
            self.result = 'basarili'
            return
        if self.timed_out(T_INIS):
            self.fail('inis tamamlanmadi: ' + ', '.join(
                f'uav_{i} (z {self.last[i].p.z:.1f})' for i in self.active if self.last[i].armed))

    def phase_ACIL_INIS(self):
        air = self.active + sorted(self.solo)
        if all(not self.last[i].armed for i in air) or self.timed_out(T_INIS):
            self.result = self.fail_reason

    def summary(self):
        """inisler (batarya, sure) ve her drone'un havada aldigi yol"""
        out = {'bataryalar': {f'uav_{i}': b for i, b in self.batarya.items()}, 'inisler': []}
        print(f'  --- inisler ({"paralel" if self.a.paralel else "serial: ortak alcalma, sirayla inis"}) ---')
        t_ya = self.times.get('YAKLASMA')
        for L in self.plan:
            t = L.t
            r = {'sira': L.sira + 1, 'drone': f'uav_{L.k}', 'batarya': L.bat, 'ugv': L.ugv, 'tag': L.tag,
                 'durum': L.durum, 'ayrilma_devir_s': None, 'devir_indi_s': None}
            line = f'  {L.sira + 1}. uav_{L.k} %{L.bat} -> {L.ugv}: {L.durum}'
            if 'ayrilma' in t and 'devir' in t:
                r['ayrilma_devir_s'] = round(t['devir'] - t['ayrilma'], 1)
                line += f' | ayrilma -> devir {r["ayrilma_devir_s"]:.0f} s'
            if 'devir' in t and 'indi' in t:
                r['devir_indi_s'] = round(t['indi'] - t['devir'], 1)
                line += f', devir -> indi {r["devir_indi_s"]:.0f} s'
            if 'indi' in t and t_ya:
                r['yaklasma_basindan_indi_s'] = round(t['indi'] - t_ya, 1)
                line += f' (yaklasmanin {r["yaklasma_basindan_indi_s"]:.0f}. s)'
            if L.devir_bilgi:
                r['devirde_hedefe_yatay_m'] = round(L.devir_bilgi[0], 2)
                r['devir_irtifa_m'] = round(L.devir_bilgi[1], 1)
            r['drone_mission_fazlari'] = L.faz_log
            out['inisler'].append(r)
            print(line)
        rows = {}
        for (ph, i), (dist, vmax, _) in self.odo.items():
            rows.setdefault(i, {})[ph] = (dist, vmax)
        out['asama_yol_m'] = {f'uav_{i}': {ph: round(v[0], 1) for ph, v in r.items()} for i, r in rows.items()}
        out['yaklasma_maks_hiz'] = {f'uav_{i}': round(r.get('YAKLASMA', (0, 0))[1], 2) for i, r in rows.items()}
        print('  --- havada alinan yatay yol [m] (asama asama) ---')
        phs = ['KALKIS', 'FORMASYON', 'BEKLEME', 'YAKLASMA', 'INISLER', 'YENI_LIDER', 'ESKORT']
        print('  ' + 'drone'.ljust(7) + ''.join(p[:9].rjust(10) for p in phs) + '    toplam')
        for i in sorted(rows):
            r = rows[i]
            print('  ' + f'uav_{i}'.ljust(7) + ''.join(f'{r.get(p, (0, 0))[0]:10.1f}' for p in phs)
                  + f'{sum(v[0] for v in r.values()):10.1f}')
        return out

    def finish(self):
        if self.completed and (self.result is None or str(self.result).startswith('iptal')):
            self.result = 'basarili'
        super().finish()
        ozet = self.summary_text or self.summary()
        self.u.close()
        path = os.path.join(self.a.kayit, 'test.json')
        with open(path) as f:
            meta = json.load(f)
        meta['gorev'] = {'ugv_hedef': list(self.ugv_goal) if self.ugv_goal else 'rviz',
                         'batarya': {f'uav_{i}': b for i, b in self.batarya.items()},
                         'batarya_tohum': self.a.tohum if not self.a.batarya else None,
                         'mod': self.a.mod,
                         'inis_plani': [{'drone': f'uav_{L.k}', 'batarya': L.bat, 'ugv': L.ugv, 'tag': L.tag,
                                         'ileri': L.f, 'sol': L.l, 'bekleme_ileri': L.gf, 'bekleme_sol': L.gl,
                                         'zaman': L.t} for L in self.plan]}
        meta['ozet_gorev'] = ozet
        with open(path, 'w') as f:
            json.dump(meta, f, indent=2, ensure_ascii=False, default=lambda x: None)


def main():
    ap = argparse.ArgumentParser(description='Suru + UGV gorevi (durum makinesi)')
    ap.add_argument('--kayit', default='')
    ap.add_argument('--n', type=int, default=5)
    ap.add_argument('--leader', type=int, default=1)
    ap.add_argument('--graph', default='wing')
    ap.add_argument('--shape', default='V')
    ap.add_argument('--spacing', type=float, default=5.0)
    ap.add_argument('--altitude', type=float, default=30.0)
    ap.add_argument('--observe-height', type=float, default=15.0)
    ap.add_argument('--mod', choices=['paralel', 'serial'], default='paralel',
                    help='paralel: inisler ayni anda | serial: hepsi birlikte alcalir, sirayla iner')
    ap.add_argument('--gozlem-acikligi', type=float, default=3.0,
                    help='15 m bekleme noktalari UGV\'lerden disari dogru bu kadar [m]')
    ap.add_argument('--descend-distance', type=float, default=100.0,
                    help='suru (lider) UGV\'ye bu yatay mesafede iken 1. inis baslar [m]')
    ap.add_argument('--ugv-hedef', default='', help='bos: RViz\'den verilir; "x,y,yaw_derece" (map): otomatik gonderilir')
    ap.add_argument('--ugv-ns', default='/a200_0000', help='lider UGV (Nav2, GPS, hiz)')
    ap.add_argument('--ugvs', default='a200_0000:0:0:0',
                    help='inise musait UGV\'ler "ns:tag:ileri:sol;..." (ofset lider UGV\'nin govde frame\'inde)')
    ap.add_argument('--batarya', default='', help='"b1,b2,..." [%%] (uav_1, uav_2, ...); bos: rastgele %%30-70')
    ap.add_argument('--tohum', default='', help='rastgele batarya tohumu (bos: zamandan)')
    ap.add_argument('--sadece-plan', action='store_true', help='bataryalari ve inis planini yaz, cik (gorev.sh)')
    ap.add_argument('--dogus', default='')
    ap.add_argument('--senaryo', choices=['gorev', 'inis'], default='gorev',
                    help="inis: yalnizca inecek drone'lar; kalkis --altitude (40 m), RViz 'Publish Point' ile secilen "
                         "noktaya 40 m'de gidilir, 'Inisi baslat' ile UGV'lere yonelip inerler (inis_senaryosu.sh)")
    ap.add_argument('--konum-irtifa', type=float, default=40.0, help='senaryo inis: secilen noktadaki irtifa [m]')
    ap.add_argument('--manuel', action='store_true',
                    help="kalkis icin komut beklenir (/suru_gorev/komut 'kalkis'; RViz 'Suru Gorev' paneli)")
    ap.add_argument('--ds', type=float, default=2.5)
    a = ap.parse_args()
    a.tohum = int(a.tohum) if a.tohum.strip() else int(time.time()) % 100000
    a.paralel = a.mod == 'paralel'
    if a.sadece_plan:
        b = batarya_uret(a.n, a.batarya, a.tohum)
        print('BATARYA ' + ','.join(str(b[i]) for i in sorted(b)))
        print(f'TOHUM {a.tohum}')
        for k, bat, ns, tag, f, l in inis_plani(b, ugv_listesi(a.ugvs)):
            gf, gl = gozlem_noktasi(f, l, a.gozlem_acikligi)
            print(f'INIS {k} {bat} {ns} {tag} {f:.2f} {l:.2f} {gf:.2f} {gl:.2f}')
        return
    if not a.kayit:
        ap.error('--kayit gerekli')
    # SuruTest'in bekledigi ama gorevde kullanilmayan ayarlar
    a.speed, a.route, a.corner_radius = 0.0, '0,0,0,0', 0.0

    rclpy.init()
    node = SuruGorev(a)
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.result = node.result or 'iptal (CTRL+C)'
    node.finish()
    ok = node.result == 'basarili'
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
