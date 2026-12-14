#!/usr/bin/env python3
"""
Suru formasyon testinin otonom akisi. suru_test.sh calistirir; elle de calisabilir
(simulasyon + formation.launch.py acikken).

  hepsi hazir (PX4 on-ucus kontrolleri gecti, tahmini konum dogus noktasinda)
  -> takeoff -> hepsi irtifada -> formation -> formasyon oturdu -> go (lider rotaya baslar)
  -> lider "route_done" -> home (herkes kendi kalkis noktasinin ustune, kademeli irtifada)
  -> land (dikey, kalktigi yere) -> hepsi indi (disarm)

Kayit klasorune yazar:
  durum.csv    her drone'un SwarmState mesajlari (50 Hz, sim zamani)
  olaylar.csv  gonderilen komutlar ve agent olaylari
  test.json    ayarlar, asama zamanlari, ozet (MATLAB formation.plotGazeboRun okur)
Cikis kodu: 0 test tamamlandi, 1 bir asama basarisiz / iptal.
"""
import argparse
import datetime
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from swarm_interfaces.msg import SwarmState

# asama esikleri
IRTIFA_TOL = 0.5        # [m] kalkis: hedef irtifaya uzaklik
DURGUN_HIZ = 0.3        # [m/s] "durdu" sayilan hiz
FORMASYON_TOL = 0.3     # [m] formasyon oturdu: her takipcinin slotuna uzakligi
KALKIS_SURE = 2.0       # [s] kosul bu kadar kesintisiz saglanmali
FORMASYON_SURE = 3.0
ROTA_SONU_BEKLE = 5.0   # [s] rota bitince takipciler otursun diye
DOGUS_TOL = 1.0         # [m] tahmini konum ile dogus noktasi arasi (EKF oturdu mu)
HAZIR_SURE = 3.0
EV_TOL = 0.3            # [m] eve donus: hedefe uzaklik
EV_SURE = 2.0
# zaman asimlari [sim s]
T_HAZIR = 180.0
T_KALKIS = 150.0
T_FORMASYON = 120.0
T_EV = 150.0
T_INIS = 150.0


def norm(v):
    return math.sqrt(sum(c * c for c in v))


def vec(m):
    return (m.x, m.y, m.z)


class SuruTest(Node):
    def __init__(self, a):
        super().__init__('suru_test')
        self.a = a
        self.ids = list(range(1, a.n + 1))
        self.fol = [i for i in self.ids if i != a.leader]
        self.last = {}               # id -> son SwarmState
        self.seen = {}               # id -> son mesajin duvar saati
        self.sim = None              # sim zamani [s]
        self.wall0 = time.monotonic()
        self.phase = None
        self.result = None           # None: suruyor | 'basarili' | hata metni
        self.ok_since = None
        self.times = {}              # asama -> sim zamani
        self.route = None            # lider bildirdi: start, uzunluk, sure
        self.route_done = None       # sim zamani
        self.ground = {}
        self.stats = {i: {'n': 0, 'sum': 0.0, 'max': 0.0} for i in self.fol}
        self.dmin = {'FORMASYON': (float('inf'), None), 'ROTA': (float('inf'), None)}
        self.next_report = 0.0
        self.emergency = False
        self.spawn = [tuple(float(v) for v in s.split(',')) for s in a.dogus.split()] if a.dogus else []
        if self.spawn and len(self.spawn) != a.n:
            raise SystemExit(f'--dogus {len(self.spawn)} nokta, n = {a.n}')

        os.makedirs(a.kayit, exist_ok=True)
        self.f = open(os.path.join(a.kayit, 'durum.csv'), 'w', buffering=1)
        self.f.write('t,id,mode,armed,offboard,px,py,pz,vx,vy,vz,xix,xiy,xiz,psi,dpsi,ax,ay,az\n')
        self.ev = open(os.path.join(a.kayit, 'olaylar.csv'), 'w', buffering=1)
        self.ev.write('t,tur,metin\n')

        self.cmd_pub = self.create_publisher(String, '/swarm/command', 10)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(String, '/swarm/event', self.on_event, 10)
        for i in self.ids:
            self.create_subscription(SwarmState, f'/swarm/uav_{i}/state', self.on_state, qos_profile_sensor_data)
        self.create_timer(0.1, self.step)
        self.enter('HAZIRLIK')
        self.say(f'{a.n} drone, lider uav_{a.leader} | sekil {a.shape}, aralik {a.spacing:g} m, '
                 f'irtifa {a.altitude:g} m, lider hizi {a.speed:g} m/s')
        self.say("agent'lar ve PX4'ler bekleniyor (PX4'lerin hazir olmasi ~30 s)...")

    # ---- yardimcilar ------------------------------------------------------------
    def say(self, text):
        print(f'[{time.monotonic() - self.wall0:6.1f} s] {text}', flush=True)

    def enter(self, phase):
        self.phase = phase
        self.phase_wall = time.monotonic()
        self.phase_sim = self.sim
        self.ok_since = None
        if self.sim is not None:
            self.times[phase] = self.sim

    def elapsed(self):
        """asamada gecen sim zamani (sim saati yoksa duvar saati)"""
        if self.sim is None or self.phase_sim is None:
            return time.monotonic() - self.phase_wall
        return self.sim - self.phase_sim

    def timed_out(self, limit):
        # sim zamani; sim donarsa diye duvar saatiyle de ust sinir
        return self.elapsed() > limit or time.monotonic() - self.phase_wall > 3.0 * limit

    def held(self, cond, seconds):
        """cond 'seconds' boyunca kesintisiz dogru mu"""
        now = self.sim if self.sim is not None else time.monotonic()
        if not cond:
            self.ok_since = None
            return False
        if self.ok_since is None:
            self.ok_since = now
        return now - self.ok_since >= seconds

    def send(self, text):
        self.cmd_pub.publish(String(data=text))
        self.ev.write(f'{self.sim or 0.0:.3f},komut,{text}\n')

    def p(self, i):
        return vec(self.last[i].p)

    def stamp(self, m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def at(self, i, t):
        """drone i'nin t anindaki konumu (son mesajdan hizla ileri/geri)"""
        m = self.last[i]
        dt = t - self.stamp(m)
        return tuple(pc + vc * dt for pc, vc in zip(vec(m.p), vec(m.v)))

    def follower_errors(self):
        """takipci i: |xi_i - lider konumu| = slotuna uzakligi (kendi yon tahminiyle)"""
        err = {}
        for i in self.fol:
            m = self.last[i]
            pl = self.at(self.a.leader, self.stamp(m))
            err[i] = norm([a - b for a, b in zip(vec(m.xi), pl)])
        return err

    def min_distance(self):
        t = max(self.stamp(self.last[i]) for i in self.ids)
        P = {i: self.at(i, t) for i in self.ids}
        best = (float('inf'), None)
        for k, i in enumerate(self.ids):
            for j in self.ids[k + 1:]:
                d = norm([a - b for a, b in zip(P[i], P[j])])
                if d < best[0]:
                    best = (d, (i, j))
        return best

    # ---- abonelikler ------------------------------------------------------------
    def on_clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9
        if self.phase_sim is None:
            self.phase_sim = self.sim

    def on_state(self, m):
        self.last[m.id] = m
        self.seen[m.id] = time.monotonic()
        a = m.alpha
        self.f.write(f'{self.stamp(m):.3f},{m.id},{m.mode},{int(m.armed)},{int(m.offboard)},'
                     f'{m.p.x:.3f},{m.p.y:.3f},{m.p.z:.3f},{m.v.x:.3f},{m.v.y:.3f},{m.v.z:.3f},'
                     f'{m.xi.x:.3f},{m.xi.y:.3f},{m.xi.z:.3f},{m.psi:.4f},{m.dpsi:.4f},'
                     f'{a.x:.3f},{a.y:.3f},{a.z:.3f}\n')

    def on_event(self, m):
        self.ev.write(f'{self.sim or 0.0:.3f},olay,{m.data}\n')
        parts = m.data.split()
        if len(parts) >= 2 and parts[1] == 'route_start' and len(parts) >= 6:
            self.route = {'start': [float(parts[2]), float(parts[3])],
                          'length': float(parts[4]), 'duration': float(parts[5])}
        elif len(parts) >= 2 and parts[1] == 'route_done':
            self.route_done = self.sim

    # ---- akis -------------------------------------------------------------------
    def step(self):
        if self.result is not None:
            return
        now = time.monotonic()
        fresh = [i for i in self.ids if i in self.seen and now - self.seen[i] < 1.0]
        if self.phase != 'HAZIRLIK' and len(fresh) < len(self.ids):
            lost = [i for i in self.ids if i not in fresh]
            return self.fail(f'uav_{lost} mesaj gelmiyor (agent ya da PX4 kapandi mi?)')
        getattr(self, 'phase_' + self.phase)()

    def not_ready(self):
        """kalkisa hazir olmayan drone'lar ve nedenleri"""
        bad = []
        for k, i in enumerate(self.ids):
            m = self.last.get(i)
            if m is None:
                bad.append(f'uav_{i}: agent/PX4 konumu yok')
            elif not m.preflight_ok:
                bad.append(f'uav_{i}: PX4 on-ucus kontrolleri gecmedi')
            elif norm(vec(m.v)) > 0.2:
                bad.append(f'uav_{i}: konum tahmini oynuyor')
            elif self.spawn and math.hypot(m.p.x - self.spawn[k][0], m.p.y - self.spawn[k][1]) > DOGUS_TOL:
                bad.append(f'uav_{i}: tahmin ({m.p.x:.1f}, {m.p.y:.1f}), dogus noktasi '
                           f'({self.spawn[k][0]:g}, {self.spawn[k][1]:g})')
        return bad

    def phase_HAZIRLIK(self):
        bad = self.not_ready() if self.sim is not None else ['/clock yok']
        if self.held(not bad, HAZIR_SURE):
            self.ground = {i: self.p(i) for i in self.ids}
            txt = ', '.join(f'uav_{i} ({p[0]:.1f}, {p[1]:.1f})' for i, p in self.ground.items())
            self.say(f'hepsi hazir: {txt}')
            self.say(f'takeoff: offboard + arm, {self.a.altitude:g} m\'ye cikiliyor')
            self.send('takeoff')
            return self.enter('KALKIS')
        if bad and time.monotonic() - self.phase_wall > self.next_report + 10.0:
            self.next_report = time.monotonic() - self.phase_wall
            self.say('bekleniyor: ' + '; '.join(bad))
        if self.timed_out(T_HAZIR):
            self.fail('hazir olmayan: ' + '; '.join(bad))

    def phase_KALKIS(self):
        ok = all(m.armed and m.offboard and abs(m.p.z - self.a.altitude) < IRTIFA_TOL
                 and norm(vec(m.v)) < DURGUN_HIZ for m in self.last.values())
        if self.held(ok, KALKIS_SURE):
            self.say(f'hepsi {self.a.altitude:g} m\'de ({self.elapsed():.0f} s). formation: takipciler slotlarina gidiyor')
            self.send('formation')
            return self.enter('FORMASYON')
        if self.timed_out(T_KALKIS):
            bad = [f'uav_{i} (arm {m.armed}, offboard {m.offboard}, z {m.p.z:.1f})'
                   for i, m in self.last.items()
                   if not (m.armed and m.offboard and abs(m.p.z - self.a.altitude) < IRTIFA_TOL)]
            self.fail('kalkis tamamlanmadi: ' + ', '.join(bad))

    def phase_FORMASYON(self):
        err = self.follower_errors()
        ok = (all(self.last[i].mode == SwarmState.MODE_FORMATION for i in self.ids)
              and max(err.values()) < FORMASYON_TOL
              and all(norm(vec(m.v)) < DURGUN_HIZ for m in self.last.values()))
        self.track_distance()
        if self.held(ok, FORMASYON_SURE):
            e = ', '.join(f'uav_{i} {v:.2f} m' for i, v in err.items())
            self.say(f'formasyon oturdu ({self.elapsed():.0f} s; slotlara uzaklik {e}). go: lider rotaya basliyor')
            self.send('go')
            self.next_report = 0.0
            return self.enter('ROTA')
        if self.timed_out(T_FORMASYON):
            self.fail('formasyon oturmadi: ' + ', '.join(f'uav_{i} {v:.2f} m' for i, v in err.items()))

    def phase_ROTA(self):
        err = self.follower_errors()
        if self.route_done is None:                    # istatistik: go .. rota bitti
            for i, e in err.items():
                s = self.stats[i]
                s['n'] += 1
                s['sum'] += e
                s['max'] = max(s['max'], e)
            self.track_distance()
        el = self.elapsed()
        if self.route and el >= self.next_report:
            if self.next_report == 0.0:
                r = self.route
                self.say(f'rota {r["length"]:.0f} m, ~{r["duration"]:.0f} s')
            else:
                pl = self.p(self.a.leader)
                e = ' / '.join(f'{v:.2f}' for v in err.values())
                self.say(f'rotada {el:3.0f} s: lider ({pl[0]:.1f}, {pl[1]:.1f}) | '
                         f'takipci hatasi {e} m | en yakin cift {self.min_distance()[0]:.1f} m')
            self.next_report += 10.0
        if self.route_done is not None:
            if self.sim - self.route_done >= ROTA_SONU_BEKLE:
                self.say(f'rota tamamlandi ({self.route_done - self.times["ROTA"]:.0f} s). '
                         f'home: herkes kalkis noktasinin ustune donuyor (kademeli irtifa)')
                self.send('home')
                return self.enter('EVE_DONUS')
            return
        limit = (self.route['duration'] * 1.3 + 30.0) if self.route else 600.0
        if self.timed_out(limit):
            self.fail('lider rotayi bitirmedi (route_done gelmedi)')

    def phase_EVE_DONUS(self):
        ok = (all(m.mode == SwarmState.MODE_HOME for m in self.last.values())
              and all(m.target_err < EV_TOL and norm(vec(m.v)) < DURGUN_HIZ for m in self.last.values()))
        if self.held(ok, EV_SURE):
            self.say(f'hepsi kalkis noktasinin ustunde ({self.elapsed():.0f} s). land: dikey iniyorlar')
            self.send('land')
            return self.enter('INIS')
        if self.timed_out(T_EV):
            bad = [f'uav_{i} ({m.target_err:.1f} m)' for i, m in self.last.items() if m.target_err >= EV_TOL]
            self.fail('eve donus tamamlanmadi: ' + ', '.join(bad))

    def phase_INIS(self):
        if all(not m.armed for m in self.last.values()):
            self.say(f'hepsi indi ve motorlar durdu ({self.elapsed():.0f} s)')
            self.times['BITIS'] = self.sim
            self.result = 'basarili'
            return
        if self.timed_out(T_INIS):
            bad = [f'uav_{i} (z {m.p.z:.1f})' for i, m in self.last.items() if m.armed]
            self.fail('inis tamamlanmadi: ' + ', '.join(bad))

    def phase_ACIL_INIS(self):
        if all(not m.armed for m in self.last.values()) or self.timed_out(T_INIS):
            self.result = self.fail_reason

    def track_distance(self):
        d, pair = self.min_distance()
        if d < self.dmin[self.phase][0]:
            self.dmin[self.phase] = (d, pair)

    def fail(self, reason):
        self.say('[X] ' + reason)
        self.fail_reason = reason
        airborne = any(m.armed for m in self.last.values())
        if airborne and not self.emergency and self.phase != 'INIS':
            self.emergency = True
            self.say('havadakiler indiriliyor (land)')
            self.send('land')
            self.enter('ACIL_INIS')
        else:
            self.result = reason

    # ---- sonuc -----------------------------------------------------------------
    def finish(self):
        ozet = {'takipci_hatasi_rota': {}, 'en_kucuk_mesafe': {}}
        if self.result == 'basarili':
            self.say('=== TEST TAMAM ===')
        else:
            self.say(f'=== TEST BASARISIZ: {self.result} ===')
        for i, s in self.stats.items():
            if s['n']:
                ozet['takipci_hatasi_rota'][f'uav_{i}'] = {'ort': s['sum'] / s['n'], 'maks': s['max']}
                print(f'  uav_{i}: rota boyunca slotuna uzaklik ort {s["sum"] / s["n"]:.2f} m, maks {s["max"]:.2f} m')
        for ph, (d, pair) in self.dmin.items():
            if pair:
                ozet['en_kucuk_mesafe'][ph.lower()] = {'m': d, 'cift': list(pair)}
                print(f'  en kucuk drone arasi mesafe ({ph.lower()}): {d:.2f} m (uav_{pair[0]} - uav_{pair[1]})')
        a = self.a
        meta = {
            'tarih': datetime.datetime.now().isoformat(timespec='seconds'),
            'sonuc': self.result or 'iptal',
            'ayarlar': {'n': a.n, 'leader': a.leader, 'graph': a.graph, 'shape': a.shape,
                        'spacing': a.spacing, 'altitude': a.altitude, 'speed': a.speed,
                        'route': [float(v) for v in a.route.split(',')],
                        'corner_radius': a.corner_radius, 'ds': a.ds},
            'dogus': [list(self.ground[i]) if i in self.ground else None for i in self.ids],
            'asamalar': {k.lower(): v for k, v in self.times.items()},
            'rota': dict(self.route or {}, done=self.route_done),
            'ozet': ozet,
        }
        with open(os.path.join(a.kayit, 'test.json'), 'w') as fj:
            json.dump(meta, fj, indent=2, ensure_ascii=False, default=lambda x: None)
        self.f.close()
        self.ev.close()


def main():
    ap = argparse.ArgumentParser(description='Suru formasyon testi (otonom akis)')
    ap.add_argument('--kayit', required=True, help='kayit klasoru')
    ap.add_argument('--n', type=int, default=5)
    ap.add_argument('--leader', type=int, default=1)
    ap.add_argument('--graph', default='wing')
    ap.add_argument('--shape', default='V')
    ap.add_argument('--spacing', type=float, default=5.0)
    ap.add_argument('--altitude', type=float, default=30.0)
    ap.add_argument('--speed', type=float, default=2.0)
    ap.add_argument('--route', default='0,0,-18,36,42,36,42,-4,0,0')
    ap.add_argument('--corner-radius', type=float, default=12.0)
    ap.add_argument('--ds', type=float, default=2.5)
    ap.add_argument('--dogus', default='', help='dogus noktalari "x,y x,y ..." (uav_1, uav_2, ...); EKF kontrolu icin')
    a = ap.parse_args()

    rclpy.init()
    node = SuruTest(a)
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
