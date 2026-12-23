#!/usr/bin/env python3
"""
Demo yoneticisi: tek simulasyonda (gorev.sh) senaryolari yeniden baslatmadan tetikler. RViz 'Demo Senaryolari'
paneli (ugv_formasyon_panel/DemoPanel) /demo/komut'a yazar; durum /demo/durum'da (JSON, kalici).

Senaryolar (komut -> ne olur):
  carpisma     suru ici carpisma onleme: formasyon cizgi -> sutun -> daire -> eski sekil (25 s arayla)
  ayrilma      inis sirasinda drone'lar arasi ayrilma esigi 2 m <-> 6 m (gorunsun diye; drone_mission param)
  katman       seyir katmanindan ayrilma: bir sonraki inise ayrilmayi izler (tetik yok, bilgi)
  agac_alt     inise alcalan drone'un onune / altina yapay agac (tepesi drone'un ~10 m altinda): alcalma
               agaca 3 m kala durur, agac gecilince devam eder
  agac_on      inise alcalan drone'un onune, ucus irtifasini kesen yapay agac: drone durur, yukselir, gecer
  egim         bir sonraki devirde egim esigi 30 s 0.5 dereceye iner: inisler EGIM_BEKLEME'de bekler
  pad_disi     bir sonraki INDI'den 5 s sonra o drone UGV'nin 3.5 m yanina (yere) tasinir: inis geri alinir
  tag_kaybi    bir sonraki INIS_TAKIP'te o drone'un AprilTag'i 6 s durur: TEKRAR, yeniden inis
  iptal <ad>   bekleyen (kurulmus) senaryoyu kaldirir;  agac_temizle  yapay agaclari siler
Kolaylik: inis (inisleri baslat / yeniden), kalk_katil (inmis hepsi kalkip suruye katilir), eve_don
-> /suru_gorev/komut.

  python3 demo_yonetici.py --inenler 1,3,5 --n 5      (gorev.sh baslatir)
"""
import argparse
import json
import math
import os
import re
import signal
import subprocess
import tempfile
import threading
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from swarm_interfaces.msg import SwarmState

WS = os.path.expanduser('~/ros2_swarm_drones_ws')
AD = {'carpisma': 'Suru ici carpisma onleme', 'ayrilma': "Inis sirasinda drone'lar arasi ayrilma",
      'katman': 'Seyir katmanindan guvenli ayrilma', 'agac_alt': 'Asagida agac: alcalma durur',
      'agac_on': 'Onde agac: engel kacisi', 'egim': 'Egimli landing pad', 'pad_disi': 'Pad disina inis kurtarmasi',
      'tag_kaybi': 'Tag kaybi ve yeniden deneme'}
AGAC_SDF = """<?xml version="1.0"?>
<sdf version="1.9"><model name="demo_agac"><static>true</static><link name="l">
 <visual name="govde"><pose>0 0 {gz} 0 0 0</pose><geometry><cylinder><radius>0.5</radius><length>{gl}</length></cylinder></geometry>
  <material><ambient>0.35 0.2 0.1 1</ambient><diffuse>0.35 0.2 0.1 1</diffuse></material></visual>
 <collision name="govde_c"><pose>0 0 {gz} 0 0 0</pose><geometry><cylinder><radius>0.5</radius><length>{gl}</length></cylinder></geometry></collision>
 <visual name="tac"><pose>0 0 {tz} 0 0 0</pose><geometry><sphere><radius>{tr}</radius></sphere></geometry>
  <material><ambient>0.1 0.45 0.1 1</ambient><diffuse>0.1 0.45 0.1 1</diffuse></material></visual>
 <collision name="tac_c"><pose>0 0 {tz} 0 0 0</pose><geometry><sphere><radius>{tr}</radius></sphere></geometry></collision>
</link></model></sdf>
"""
AGAC_OMUR = 90.0          # [s] yapay agac bu kadar sonra silinir (sonraki inisleri etkilemesin)


def arka(f, *args):
    """gz cagrilari yuk altinda saniyeler surebiliyor: dugumu (tetikleri) bekletmesin"""
    threading.Thread(target=f, args=args, daemon=True).start()


def sh(cmd, timeout=10):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return ''


class Demo(Node):
    def __init__(self, a):
        super().__init__('demo_yonetici')
        self.a = a
        self.inenler = [int(x) for x in a.inenler.split(',') if x]
        self.ids = list(range(1, a.n + 1))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.durum_pub = self.create_publisher(String, '/demo/durum', latched)
        self.gorev_pub = self.create_publisher(String, '/suru_gorev/komut', 10)
        self.create_subscription(String, '/demo/komut', self.on_komut, 10)
        self.gorev = {}                                   # /suru_gorev/durum (JSON)
        self.create_subscription(String, '/suru_gorev/durum', self.on_gorev, latched)
        self.st = {}
        self.yer = {}                                     # id -> son asagi mesafe [m]
        for i in self.ids:
            self.create_subscription(SwarmState, f'/swarm/uav_{i}/state',
                                     lambda m, i=i: self.st.__setitem__(i, m), qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/uav_{i}/mesafe/asagi',
                                     lambda m, i=i: self.on_asagi(i, m), qos_profile_sensor_data)
        self.durum = {k: {'durum': 'hazir', 'not': ''} for k in AD}
        self.ayrilma = 2.0
        self.satirlar = []
        self.faz_once = {}                                # lander -> son faz (tetikler icin)
        self.isler = []                                   # (zaman, fonksiyon): zamanlanmis adimlar
        self.agaclar = {}                                 # ad -> silinme zamani
        self.agac_no = 0
        self.sekil_once = None
        self.param_cli = {d: self.create_client(SetParameters, f'/{d}/set_parameters')
                          for d in [f'drone_mission_uav_{k}' for k in self.inenler] + ['egim_bekci']}
        self.create_timer(0.2, self.adim)
        self.create_timer(1.0, self.yayinla)
        self.say(f"demo yoneticisi hazir: inen drone'lar {', '.join(f'uav_{k}' for k in self.inenler)}")

    # ---- yardimcilar -------------------------------------------------------------------
    def say(self, t):
        self.get_logger().info(t)
        self.satirlar = (self.satirlar + [f'[{time.strftime("%H:%M:%S")}] {t}'])[-14:]

    def ayarla(self, ad, durum, not_=''):
        self.durum[ad] = {'durum': durum, 'not': not_}

    def gorev_komut(self, k):
        self.gorev_pub.publish(String(data=k))
        self.say(f'-> suru_gorev: {k}')

    def sonra(self, sn, f):
        self.isler.append((time.monotonic() + sn, f))

    def on_gorev(self, m):
        try:
            self.gorev = json.loads(m.data)
        except ValueError:
            pass

    def on_asagi(self, i, m):
        r = [x for x in m.ranges if math.isfinite(x) and m.range_min <= x <= m.range_max]
        if r:
            self.yer[i] = min(r)

    def lander(self, k):
        return next((L for L in self.gorev.get('inisler', []) if L.get('uav') == k), None)

    def param(self, dugum, ad, deger):
        """rcl SetParameters (ros2 param set yuk altinda servisi bulamayabiliyor)"""
        cli = self.param_cli.get(dugum)
        if cli is None:
            cli = self.param_cli[dugum] = self.create_client(SetParameters, f'/{dugum}/set_parameters')
        if not cli.service_is_ready() and not cli.wait_for_service(timeout_sec=1.0):
            self.say(f'[!] {dugum} parametre servisi hazir degil ({ad} = {deger})')
            return
        r = SetParameters.Request()
        r.parameters = [Parameter(name=ad, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                                double_value=float(deger)))]
        cli.call_async(r)

    # ---- komutlar -----------------------------------------------------------------------
    def on_komut(self, m):
        p = m.data.strip().split()
        if not p:
            return
        k = p[0]
        if k == 'iptal' and len(p) > 1 and p[1] in self.durum:
            if self.durum[p[1]]['durum'] == 'bekliyor':
                self.ayarla(p[1], 'hazir')
                self.say(f'{AD[p[1]]}: iptal')
            return
        if k == 'agac_temizle':
            for ad in list(self.agaclar):
                self.agac_sil(ad)
            return
        if k in ('inis', 'eve_don'):
            return self.gorev_komut(k)
        if k == 'kalk_katil':
            ids = [str(x['uav']) for x in self.gorev.get('inmis', [])]
            return self.gorev_komut('kalk ' + ' '.join(ids)) if ids else self.say("kalk: inmis drone yok")
        if k not in AD:
            return self.say(f"bilinmeyen komut '{m.data}'")
        if self.durum[k]['durum'] in ('bekliyor', 'calisiyor') and k != 'ayrilma':
            return self.say(f'{AD[k]}: zaten {self.durum[k]["durum"]}')
        getattr(self, 's_' + k)()

    def s_carpisma(self):
        faz = self.gorev.get('faz', '')
        if faz in ('HAZIRLIK', 'KALKIS', 'INIS', 'EVE_DONUS', ''):
            return self.say(f'carpisma: suru formasyonda degil ({faz or "durum yok"})')
        self.sekil_once = self.gorev.get('sekil', 'v')
        sira = [s for s in ('line', 'column', 'circle') if s != self.sekil_once] + [self.sekil_once]
        self.ayarla('carpisma', 'calisiyor', 'sekiller: ' + ' -> '.join(sira))
        self.say(f'{AD["carpisma"]}: ' + ' -> '.join(sira) + ' (25 s arayla). IZLE: cizgi -> sutun gecisi')
        for j, s in enumerate(sira):
            self.sonra(25.0 * j, lambda s=s: self.gorev_komut(f'sekil {s}'))
        self.sonra(25.0 * len(sira), lambda: (self.ayarla('carpisma', 'bitti', 'formasyon degisimleri bitti'),
                                              self.say('carpisma: bitti')))

    def s_ayrilma(self):
        self.ayrilma = 2.0 if self.ayrilma > 2.0 else 6.0
        for k in self.inenler:
            for ad in ('separation_horizontal', 'separation_vertical'):
                self.param(f'drone_mission_uav_{k}', ad, self.ayrilma)
        acik = self.ayrilma > 2.0
        self.ayarla('ayrilma', 'calisiyor' if acik else 'hazir',
                    f'esik {self.ayrilma:g} m' + (' (demo; gercek 2 m)' if acik else ''))
        self.say(f'{AD["ayrilma"]}: esik {self.ayrilma:g} m. ' + (
            "IZLE: paralel inislerde onceligi dusuk drone yerinde durur ('yol veriyor')" if acik else 'normal'))

    def s_katman(self):
        self.ayarla('katman', 'bekliyor', 'bir sonraki inise ayrilma')
        self.say(f'{AD["katman"]}: bir sonraki inise ayrilma izleniyor (Gazebo yandan gorunum)')

    def s_agac_alt(self):
        self.ayarla('agac_alt', 'bekliyor', "inise alcalan (zeminden > 22 m) bir drone bekleniyor")
        self.say(f'{AD["agac_alt"]}: kuruldu; bir drone inise alcalirken onune agac konacak')

    def s_agac_on(self):
        self.ayarla('agac_on', 'bekliyor', "inise alcalan (zeminden 12-30 m, > 2 m/s) bir drone bekleniyor")
        self.say(f'{AD["agac_on"]}: kuruldu; bir drone inise alcalirken onune agac konacak')

    def s_egim(self):
        self.ayarla('egim', 'bekliyor', 'bir sonraki devir')
        self.say(f'{AD["egim"]}: kuruldu; bir sonraki devirde UGV\'ler 30 s egimli gorunecek')
        if any(L.get('durum') == 'iniyor' and L.get('faz') not in ('INDI', 'INIS_BASARISIZ', 'SURU_BEKLE')
               for L in self.gorev.get('inisler', [])):
            self.egim_baslat()

    def s_pad_disi(self):
        self.ayarla('pad_disi', 'bekliyor', 'bir sonraki INDI')
        self.say(f'{AD["pad_disi"]}: kuruldu; bir sonraki inen drone UGV\'nin yanina tasinacak')

    def s_tag_kaybi(self):
        self.ayarla('tag_kaybi', 'bekliyor', 'bir sonraki INIS_TAKIP')
        self.say(f'{AD["tag_kaybi"]}: kuruldu; bir sonraki INIS_TAKIP\'te AprilTag 6 s duracak')

    # ---- tetikler -------------------------------------------------------------------------
    def egim_baslat(self):
        self.ayarla('egim', 'calisiyor', 'esik 0.5 derece, 30 s')
        self.say('egim: esik 0.5 derece (butun UGV\'ler egimli). IZLE: EGIM_BEKLEME, panelde kirmizi UGV')
        self.param('egim_bekci', 'geri_esik', 0.3)
        self.param('egim_bekci', 'esik', 0.5)

        def bitir():
            self.param('egim_bekci', 'geri_esik', 7.0)
            self.param('egim_bekci', 'esik', 10.0)
            self.ayarla('egim', 'bitti', 'esik 10 dereceye dondu: inisler devam')
            self.say('egim: esik 10 dereceye geri alindi, inisler kendiliginden devam etmeli')
        self.sonra(30.0, bitir)

    def tag_durdur(self, k):
        pid = None
        for p in sh('pgrep -f apriltag_node').split():
            try:
                cmd = open(f'/proc/{p}/cmdline', 'rb').read().replace(b'\0', b' ').decode()
            except OSError:
                continue
            if re.search(rf'__ns:=/uav_{k}( |$)', cmd):
                pid = int(p)
        if pid is None:
            self.ayarla('tag_kaybi', 'hazir', f'uav_{k} AprilTag sureci bulunamadi')
            return self.say(f'[!] tag_kaybi: uav_{k} AprilTag sureci bulunamadi')
        os.kill(pid, signal.SIGSTOP)
        self.ayarla('tag_kaybi', 'calisiyor', f'uav_{k}: AprilTag 6 s durduruldu')
        self.say(f"tag_kaybi: uav_{k} AprilTag'i 6 s durduruldu. IZLE: 'TEKRAR', 15 m'ye cikis, yeniden inis")

        def devam():
            try:
                os.kill(pid, signal.SIGCONT)
            except OSError:
                pass
            self.ayarla('tag_kaybi', 'bitti', f'uav_{k}: AprilTag yeniden calisiyor; yeniden inis izleniyor')
            self.say(f'tag_kaybi: uav_{k} AprilTag yeniden calisiyor')
        self.sonra(6.0, devam)

    def pad_disi(self, k, ugv):
        out = sh(f'gz model -m "{ugv}/robot" -p', 15)
        sayi = re.findall(r'\[([^\]]+)\]', out)
        try:
            x, y, z = (float(v) for v in sayi[0].split()[:3])
            yaw = float(sayi[1].split()[2])
        except (IndexError, ValueError):
            self.ayarla('pad_disi', 'hazir', f'{ugv} konumu okunamadi')
            return self.say(f'[!] pad_disi: {ugv} konumu okunamadi')
        nx, ny = x + 3.5 * math.sin(yaw), y - 3.5 * math.cos(yaw)
        try:                                              # agac olmayan taraf (hata_senaryosu.sh ile ayni)
            import numpy as np
            t = np.load(os.path.join(WS, 'suru_kayit', 'agac_noktalari.npy'))
            for d in (3.5, -3.5, 5.0, -5.0):
                cx, cy = x + d * math.sin(yaw), y - d * math.cos(yaw)
                if not ((abs(t[:, 0] - cx) < 5) & (abs(t[:, 1] - cy) < 5)).any():
                    nx, ny = cx, cy
                    break
        except (OSError, ImportError):
            pass
        model = f'x500_gimbal_{k - 1}'
        sh(f'gz service -s /world/{self.a.world}/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean '
           f'--timeout 5000 --req \'name: "{model}", position: {{x: {nx:.2f}, y: {ny:.2f}, z: {z + 0.4:.2f}}}, '
           f'orientation: {{w: 1}}\'', 15)
        self.ayarla('pad_disi', 'calisiyor', f'uav_{k} {ugv}\'nin yanina tasindi')
        self.say(f"pad_disi: uav_{k} {ugv}'nin 3.5 m yanina tasindi. IZLE: 'INIS GERI ALINDI', kalkis, yeniden inis")

    def agac_koy(self, ad_tur, i, m, ileri, tepe, tac_r, tac_z):
        """i'nin hiz yonunde 'ileri' m'ye; tepe ve tac zeminden [m]"""
        v = math.hypot(m.v.x, m.v.y)
        ux, uy = (m.v.x / v, m.v.y / v) if v > 0.3 else (1.0, 0.0)
        x, y = m.p.x + ux * ileri, m.p.y + uy * ileri
        zemin = m.p.z - self.yer.get(i, m.p.z)
        self.agac_no += 1
        ad = f'demo_agac_{self.agac_no}'
        govde = max(tac_z - tac_r * 0.5, 1.0)
        sdf = AGAC_SDF.format(gz=govde / 2, gl=govde, tz=tac_z, tr=tac_r)
        yol = os.path.join(tempfile.gettempdir(), f'{ad}.sdf')
        with open(yol, 'w') as f:
            f.write(sdf)
        arka(sh, f'gz service -s /world/{self.a.world}/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean '
             f'--timeout 5000 --req \'sdf_filename: "{yol}", name: "{ad}", allow_renaming: false, '
             f'pose: {{position: {{x: {x:.2f}, y: {y:.2f}, z: {zemin:.2f}}}}}\'', 15)
        self.agaclar[ad] = time.monotonic() + AGAC_OMUR
        self.say(f'{ad_tur}: uav_{i}\'nin {ileri:.0f} m onune agac (tepesi zeminden {tepe:.0f} m, drone '
                 f'{m.p.z - zemin:.0f} m\'de)')

    def agac_sil(self, ad, bekle=False):
        (sh if bekle else lambda *x: arka(sh, *x))(f'gz service -s /world/{self.a.world}/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean '
           f'--timeout 5000 --req \'name: "{ad}", type: MODEL\'', 15)
        self.agaclar.pop(ad, None)
        self.say(f'{ad} silindi')

    def alcalan(self, min_h, max_h, min_v):
        """inise ayrilmis (SOLO) ve zeminden min_h-max_h m'de, en az min_v m/s yatay hizla giden drone"""
        for L in self.gorev.get('inisler', []):
            i = L.get('uav')
            m = self.st.get(i)
            if L.get('durum') != 'alcaliyor' or m is None or m.mode != SwarmState.MODE_SOLO or i not in self.yer:
                continue
            h = self.yer[i]
            if min_h <= h <= max_h and math.hypot(m.v.x, m.v.y) >= min_v:
                return i, m, h
        return None

    def adim(self):
        simdi = time.monotonic()
        for t, f in [x for x in self.isler if x[0] <= simdi]:
            self.isler.remove((t, f))
            f()
        for ad, t in list(self.agaclar.items()):
            if simdi > t:
                self.agac_sil(ad)
        # faz gecisleri (drone_mission)
        for L in self.gorev.get('inisler', []):
            k, faz, once = L.get('uav'), L.get('faz'), self.faz_once.get(L.get('uav'))
            if faz == once:
                continue
            self.faz_once[k] = faz
            if once in (None, '-', 'SURU_BEKLE') and faz not in (None, '-', 'SURU_BEKLE'):
                if self.durum['egim']['durum'] == 'bekliyor':
                    self.egim_baslat()
            if faz == 'INIS_TAKIP' and self.durum['tag_kaybi']['durum'] == 'bekliyor':
                self.tag_durdur(k)
            if faz == 'INDI' and self.durum['pad_disi']['durum'] == 'bekliyor':
                self.ayarla('pad_disi', 'calisiyor', f'uav_{k} indi; 5 s sonra tasinacak')
                self.sonra(5.0, lambda k=k, u=L.get('ugv'): arka(self.pad_disi, k, u))
            if faz == 'INDI' and self.durum['pad_disi']['durum'] == 'calisiyor' and 'tasindi' in \
                    self.durum['pad_disi']['not'] and f'uav_{k} ' in self.durum['pad_disi']['not']:
                self.ayarla('pad_disi', 'bitti', f'uav_{k} yeniden indi')
                self.say(f'pad_disi: uav_{k} yeniden indi')
            if faz == 'INDI' and self.durum['tag_kaybi']['durum'] == 'bitti' and f'uav_{k}:' in \
                    self.durum['tag_kaybi']['not']:
                self.ayarla('tag_kaybi', 'hazir', f'uav_{k} yeniden denemeyle indi')
                self.say(f'tag_kaybi: uav_{k} indi')
        # seyir katmanindan ayrilma: inise ayrilan ilk drone
        if self.durum['katman']['durum'] == 'bekliyor':
            L = next((L for L in self.gorev.get('inisler', []) if L.get('durum') == 'alcaliyor'), None)
            if L is not None:
                self.ayarla('katman', 'calisiyor', f"uav_{L['uav']} inise ayrildi")
                self.say(f"katman: uav_{L['uav']} inise ayrildi. IZLE: once dikey ~4 m, sonra yatay")
                self.sonra(40.0, lambda: self.ayarla('katman', 'bitti', 'izlendi'))
        # yapay agaclar
        if self.durum['agac_alt']['durum'] == 'bekliyor':
            r = self.alcalan(22.0, 60.0, 1.0)
            if r:
                i, m, h = r
                tepe = h - 10.0                           # drone'un 10 m altinda; 3 m kala durmali
                self.agac_koy('agac_alt', i, m, max(12.0, 2.0 * math.hypot(m.v.x, m.v.y)), tepe, 5.0, tepe - 5.0)
                self.ayarla('agac_alt', 'calisiyor', f'uav_{i}: agac onunde/altinda')
                self.sonra(AGAC_OMUR, lambda: self.ayarla('agac_alt', 'bitti', 'agac silindi'))
        if self.durum['agac_on']['durum'] == 'bekliyor':
            r = self.alcalan(12.0, self.a.altitude - 10.0, 2.0)
            if r:
                i, m, h = r
                v = math.hypot(m.v.x, m.v.y)
                self.agac_koy('agac_on', i, m, max(25.0, 3.5 * v), h + 7.0, 5.0, h + 2.0)
                self.ayarla('agac_on', 'calisiyor', f'uav_{i}: onunde agac')
                self.sonra(AGAC_OMUR, lambda: self.ayarla('agac_on', 'bitti', 'agac silindi'))

    def yayinla(self):
        g = self.gorev
        d = {'senaryolar': [{'ad': k, 'baslik': AD[k], **self.durum[k]} for k in AD],
             'ayrilma': self.ayrilma, 'satirlar': self.satirlar, 'faz': g.get('faz', ''),
             'inis_hazir': bool(g.get('inis_hazir')), 'inmis': [x['uav'] for x in g.get('inmis', [])],
             'agaclar': list(self.agaclar), 'gorev_var': bool(g)}
        self.durum_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--inenler', default='1,3,5')
    ap.add_argument('--n', type=int, default=5)
    ap.add_argument('--world', default='baylands')
    ap.add_argument('--altitude', type=float, default=40.0)
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = Demo(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        for ad in list(n.agaclar):
            n.agac_sil(ad, bekle=True)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
