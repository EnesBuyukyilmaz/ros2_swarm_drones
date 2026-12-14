#!/usr/bin/env python3
"""
Engel (agac) testi senaryosu: engel_testi.sh calistirir. drone_mission (suru modu kapali) sahte bir UGV'nin
15 m ustune gider; sahte UGV once agacin obur yanina, sonra agacin tam altina konur.

  1. asama GECIS: drone agacin batisinda 15 m'ye cikmis; UGV agacin dogusunda -> 15 m'de dogrudan agacin
     icinden gecen rota. Beklenen: ENGEL_KACIS (yatay halka), agacin ustune cikip gecme, UGV'nin ustunde
     yeniden 15 m'ye inme.
  2. asama ALCALMA: UGV agacin altinda -> hedef agacin icinde (15 m < agac tepesi). Beklenen: drone agacin
     ustunde kalir, kanopiye girmez.
Kayit: <kayit>/iz.csv (sim t, dunya x y z, faz, asama), sonda ozet: fazlar, en yuksek irtifa ve izin agac
mesh noktalarina en kucuk 3B uzakligi (agac noktalari: --agac-noktalari, Gazebo dunya frame'inde .npy).
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
import rclpy.node
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

LAT0, LON0, ALT0 = 37.412173071650805, -121.998878727967, 38.0


def enu_to_ll(e, n):
    a, f = 6378137.0, 1.0 / 298.257223563
    e2 = f * (2 - f)
    s = math.sin(math.radians(LAT0))
    d = 1 - e2 * s * s
    rm, rn = a * (1 - e2) / d ** 1.5, a / math.sqrt(d)
    return LAT0 + math.degrees(n / rm), LON0 + math.degrees(e / (rn * math.cos(math.radians(LAT0))))


class Test(rclpy.node.Node):
    def __init__(self, a):
        super().__init__('engel_testi')
        self.a = a
        self.sim = None
        self.lp = None
        self.faz = '-'
        self.fazlar = []
        self.asama = 'GECIS'
        self.ugv = (a.dogu, a.agac_y)
        self.asama_t = None
        self.varis_t = None
        os.makedirs(a.kayit, exist_ok=True)
        self.f = open(os.path.join(a.kayit, 'iz.csv'), 'w', buffering=1)
        self.f.write('t,x,y,z,faz,asama,asagi,ileri,yatay,yatay_yon,yukari,sensor_yas\n')
        self.sens = {}                       # ad -> (en kucuk menzil, yon [derece, govde], alinma sim t)
        for ad in ('asagi', 'ileri', 'yatay', 'yukari'):
            self.create_subscription(LaserScan, f'/uav_1/mesafe/{ad}', lambda m, ad=ad: self.on_scan(ad, m),
                                     qos_profile_sensor_data)
        self.iz = []
        px4 = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/uav_1/fmu/out/vehicle_local_position_v1',
                                 lambda m: setattr(self, 'lp', m), px4)
        self.create_subscription(String, '/landing/phase', self.on_faz, latched)
        self.fix = self.create_publisher(NavSatFix, '/test_ugv/fix', 10)
        self.odom = self.create_publisher(Odometry, '/test_ugv/odom', 10)
        self.create_timer(0.1, self.adim)

    def on_scan(self, ad, m):
        nh = max(1, round((m.angle_max - m.angle_min) / m.angle_increment) + 1) if m.angle_increment > 0 else 1
        en, yon = float('inf'), float('nan')
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min <= r <= m.range_max and r < en:
                en, yon = r, math.degrees(m.angle_min + (i % nh) * m.angle_increment)
        self.sens[ad] = (en, yon, self.sim or 0.0)

    def on_clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9

    def on_faz(self, m):
        self.faz = m.data
        self.fazlar.append((self.sim or 0.0, m.data))
        print(f'[{self.sim or 0:7.1f}] faz: {m.data}', flush=True)

    def dunya(self):
        lp = self.lp
        return self.a.dogus_x + lp.y, self.a.dogus_y + lp.x, self.a.dogus_z - lp.z

    def adim(self):
        if self.sim is None:
            return
        lat, lon = enu_to_ll(*self.ugv)
        f = NavSatFix()
        f.header.stamp = self.get_clock().now().to_msg()
        f.header.frame_id = 'gps'
        f.status.status = 0
        f.latitude, f.longitude, f.altitude = lat, lon, ALT0 + self.a.ugv_z
        self.fix.publish(f)
        o = Odometry()
        o.header.frame_id = 'map'
        o.pose.pose.position.x, o.pose.pose.position.y = self.ugv
        o.pose.pose.orientation.w = 1.0
        self.odom.publish(o)
        if self.lp is None:
            return
        x, y, z = self.dunya()
        if abs(x) > 2000 or abs(y) > 2000 or abs(z) > 500:
            print(f'[{self.sim:7.1f}] [x] drone konumu anlamsiz ({x:.0f}, {y:.0f}, {z:.0f}): Gazebo fizigi patladi '
                  '(carpisma?); test durduruluyor', flush=True)
            raise SystemExit
        self.iz.append((self.sim, x, y, z))
        g = lambda ad: self.sens.get(ad, (float('nan'), float('nan'), -1.0))
        yas = max((self.sim - g(ad)[2]) for ad in ('asagi', 'ileri', 'yatay', 'yukari'))
        self.f.write(f'{self.sim:.2f},{x:.2f},{y:.2f},{z:.2f},{self.faz},{self.asama},{g("asagi")[0]:.2f},'
                     f'{g("ileri")[0]:.2f},{g("yatay")[0]:.2f},{g("yatay")[1]:.0f},{g("yukari")[0]:.2f},{yas:.2f}\n')
        if self.asama_t is None:
            self.asama_t = self.sim
        d = math.hypot(x - self.ugv[0], y - self.ugv[1])
        if int(self.sim * 10) % 10 == 0:
            print(f'[{self.sim:7.1f}] {self.asama}: drone ({x:6.1f}, {y:6.1f}, {z:5.1f}) | UGV\'ye yatay {d:5.1f} m '
                  f'| faz {self.faz} | sensor asagi {g("asagi")[0]:.1f} ileri {g("ileri")[0]:.1f} yatay '
                  f'{g("yatay")[0]:.1f}@{g("yatay")[1]:.0f} yukari {g("yukari")[0]:.1f} (yas {yas:.1f} s)', flush=True)
        if self.asama == 'GECIS':
            ok = d < 2.0 and abs(z - (self.a.ugv_z + 15.0)) < 1.5 and self.faz in ('BEKLEME', 'TEKRAR_BEKLEME')
            self.varis_t = (self.varis_t or self.sim) if ok else None
            if (self.varis_t and self.sim - self.varis_t > 5.0) or self.sim - self.asama_t > self.a.sure:
                print(f'[{self.sim:7.1f}] GECIS bitti ({"UGV ustunde 15 m" if self.varis_t else "zaman asimi"}); '
                      'UGV agacin altina tasiniyor', flush=True)
                self.asama, self.asama_t = 'ALCALMA', self.sim
                self.ugv = (self.a.agac_x, self.a.agac_y)
        elif self.asama == 'ALCALMA' and self.sim - self.asama_t > self.a.alcalma_sure:
            self.asama = 'BITTI'
            raise SystemExit

    def ozet(self):
        iz = np.array(self.iz)
        print('\n==== OZET ====')
        print('fazlar: ' + ' -> '.join(f'{f}@{t:.0f}' for t, f in self.fazlar))
        if not len(iz):
            print('iz yok')
            return
        print(f'en yuksek: z {iz[:, 3].max():.1f} m | sure {iz[-1, 0] - iz[0, 0]:.0f} s (sim)')
        if self.a.agac_noktalari and os.path.exists(self.a.agac_noktalari):
            t = np.load(self.a.agac_noktalari)
            lo, hi = iz[:, 1:4].min(0) - 15, iz[:, 1:4].max(0) + 15
            t = t[np.all((t >= lo) & (t <= hi), axis=1)]
            if len(t):
                ip = iz[::2]
                en = np.full(len(ip), np.inf)
                for i in range(0, len(t), 20000):
                    blok = t[i:i + 20000]
                    dd = np.sqrt(((ip[:, None, 1:4] - blok[None, :, :]) ** 2).sum(-1)).min(1)
                    en = np.minimum(en, dd)
                k = int(en.argmin())
                print(f'agaca en yakin: {en[k]:.2f} m (t {ip[k, 0]:.0f} s, drone ({ip[k, 1]:.1f}, {ip[k, 2]:.1f}, '
                      f'{ip[k, 3]:.1f}))')
                with open(os.path.join(self.a.kayit, 'agac_mesafesi.csv'), 'w') as g:
                    g.write('t,x,y,z,agac_mesafesi\n')
                    for r, e in zip(ip, en):
                        g.write(f'{r[0]:.2f},{r[1]:.2f},{r[2]:.2f},{r[3]:.2f},{e:.2f}\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--kayit', required=True)
    ap.add_argument('--dogus-x', type=float, default=50.0)
    ap.add_argument('--dogus-y', type=float, default=57.0)
    ap.add_argument('--dogus-z', type=float, default=-0.9, help='doguş noktasinin zemini (PX4 yerel z = 0)')
    ap.add_argument('--agac-x', type=float, default=92.0)
    ap.add_argument('--agac-y', type=float, default=57.0)
    ap.add_argument('--dogu', type=float, default=125.0, help='1. asamada UGV x')
    ap.add_argument('--ugv-z', type=float, default=-0.9)
    ap.add_argument('--sure', type=float, default=240.0, help='GECIS en fazla [s, sim]')
    ap.add_argument('--alcalma-sure', type=float, default=90.0)
    ap.add_argument('--agac-noktalari', default='')
    a = ap.parse_args()
    rclpy.init()
    n = Test(a)
    try:
        rclpy.spin(n)
    except (SystemExit, KeyboardInterrupt):
        pass
    n.ozet()
    return 0


if __name__ == '__main__':
    sys.exit(main())
