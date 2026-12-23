#!/usr/bin/env python3
"""
Suruyu RViz'de gosterir (gorev.sh calistirir; RViz yapilandirmasi: move_drone/rviz/gorev.rviz).

Yayinlar (hepsi 'map' frame'inde; map = Gazebo dunyasi ENU, UGV'nin Nav2 haritasiyla ayni):
  /swarm/rviz                 MarkerArray: drone'lar (lider turuncu, takipciler mavi, inise
                              ayrilan mor, drone_mission'a devredilen yesil; etikette batarya ve
                              hedef UGV), izleri, formasyon baglantilari (drone'larin kendi
                              bildirdigi dinledigi komsular; lider secimiyle degisir), inise
                              ayrilan drone'dan hedef UGV'sine cizgi, UGV ustundeki gozlem noktasi
                              ve inis baslama cemberi (UGV'ye uzaklik), alcalmanin basladigi
                              noktalar, gorev durumu yazisi
  /swarm/rviz/landing_plan    Path: MATLAB'in inis plani (px4 yerel ENU -> map); suru gorevinde
                              o an inen drone'unki (/landing/uav_<i>/*)
  TF map -> uav_<i>           RViz'de 'Lideri takip' gorunumu icin (gorev.sh /tf'yi UGV'nin
                              TF alanina, /a200_0000/tf'ye yonlendirir)
  --ugv verilirse UGV surusu: araclar (kutu, tag ID'si, iz) ve takipcilerin slot noktalari
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import ColorRGBA, String
from swarm_interfaces.msg import SwarmState
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import MultiDOFJointTrajectory
from visualization_msgs.msg import Marker, MarkerArray

from suru_gorev import DATUM, ll_to_enu

TURUNCU = (1.0, 0.55, 0.0)
MAVI = (0.0, 0.75, 1.0)
YESIL = (0.2, 1.0, 0.2)
SARI = (1.0, 0.9, 0.2)
BEYAZ = (1.0, 1.0, 1.0)
MOR = (0.75, 0.35, 1.0)
KIRMIZI = (1.0, 0.25, 0.2)
MODE_SOLO = 6                                # SwarmState: inise ayrildi


def rgba(c, a=1.0):
    return ColorRGBA(r=c[0], g=c[1], b=c[2], a=a)


def parents_of(n, kind, leader):
    """formation.launch.py build_graph ile ayni: her takipcinin dinledigi komsu (cizim icin)"""
    order = [leader] + [i for i in range(1, n + 1) if i != leader]
    if kind == 'wing':
        return {order[s - 1]: (order[0] if s <= 3 else order[s - 3]) for s in range(2, n + 1)}
    if kind in ('line', 'ring'):
        return {order[k]: order[k - 1] for k in range(1, n)}
    return {i: leader for i in order[1:]}


class SuruRviz(Node):
    def __init__(self, a):
        super().__init__('suru_rviz')
        self.a = a
        self.ids = list(range(1, a.n + 1))
        self.state = {}
        self.trail = {i: [] for i in self.ids}
        self.released = set()
        self.status = ''
        self.ugv = None                      # (x, y, yaw) map
        self.descent = {}                    # drone -> (x, y, z, uzaklik): alcalmanin basladigi yer
        self.ref = {}                        # kaynak -> inen drone'un PX4 orijini (map)
        self.batarya = {}                    # drone -> %
        self.hedef = {}                      # drone -> (UGV, durum)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        for i in self.ids:
            self.create_subscription(SwarmState, f'/swarm/uav_{i}/state', self.on_state, qos_profile_sensor_data)
        self.create_subscription(String, '/swarm/mission', lambda m: setattr(self, 'status', m.data), 10)
        # engel raporlari (move_drone engel.hpp): engelin yeri kirmizi, drone'un ustunde neden / ne yapiyor
        self.engel = {}                      # drone -> (rapor, alinma ani)
        for i in self.ids:
            self.create_subscription(String, f'/uav_{i}/engel', lambda m, i=i: self.on_engel(i, m), 10)
        self.create_subscription(String, '/swarm/event', self.on_event, 10)
        self.create_subscription(String, '/swarm/handover', lambda m: self.released.add(int(m.data.split('_')[-1]))
                                 if m.data.startswith('uav_') else None, 10)
        self.create_subscription(Odometry, a.ugv_ns + '/odometry/global', self.on_ugv, 10)
        for src in ['/landing'] + [f'/landing/uav_{i}' for i in self.ids]:   # tek drone | suru gorevi
            self.create_subscription(NavSatFix, src + '/px4_ref', lambda m, src=src: self.on_ref(src, m), latched)
            self.create_subscription(MultiDOFJointTrajectory, src + '/trajectory',
                                     lambda m, src=src: self.on_plan(src, m), 10)
        self.create_subscription(String, '/swarm/inis_plani', self.on_landing_plan, latched)
        self.pub = self.create_publisher(MarkerArray, '/swarm/rviz', 10)
        self.plan_pub = self.create_publisher(Path, '/swarm/rviz/landing_plan', 10)
        self.tf = TransformBroadcaster(self)
        # UGV surusu: ilk namespace lider; ofsetler takipciler icin (liderin govde frame'inde)
        self.ugvs = [u.strip('/') for u in a.ugv.split(',') if u.strip()]
        self.ugv_off = [tuple(float(v) for v in o.split(':')) for o in a.ugv_offsets.split(';') if o.strip()]
        self.ugv_pose = {}
        self.ugv_trail = {u: [] for u in self.ugvs}
        for u in self.ugvs:
            self.create_subscription(Odometry, f'/{u}/odometry/global',
                                     lambda m, u=u: self.on_ugv_pose(u, m), 10)
        # formasyon calisirken degisebilir (RViz 'UGV Formasyon' paneli): her takipcinin gercekten
        # aldigi yer <ns>/formasyon_slotu'nda (ugv_formation_agent yayinlar, kalici)
        self.slot_of = {}
        for u in self.ugvs[1:]:
            self.create_subscription(PointStamped, f'/{u}/formasyon_slotu',
                                     lambda m, u=u: self.slot_of.__setitem__(u, (m.point.x, m.point.y)), latched)
        self.create_timer(0.2, self.publish)

    def on_ugv_pose(self, u, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = m.pose.pose.position
        self.ugv_pose[u] = (p.x, p.y, yaw)
        tr = self.ugv_trail[u]
        if not tr or math.hypot(p.x - tr[-1].x, p.y - tr[-1].y) > 0.2:
            tr.append(Point(x=p.x, y=p.y, z=0.3))
            del tr[:-5000]

    def ugv_markers(self, arr):
        for k, u in enumerate(self.ugvs):
            if u not in self.ugv_pose:
                continue
            x, y, yaw = self.ugv_pose[u]
            col = TURUNCU if k == 0 else MAVI
            box = self.marker('ugv', k, Marker.CUBE, col, 0.6)
            box.pose.position = Point(x=x, y=y, z=0.3)
            box.pose.orientation.z, box.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            box.scale.x, box.scale.y, box.scale.z = 0.99, 0.67, 0.4
            arr.markers.append(box)
            tx = self.marker('ugv_etiket', k, Marker.TEXT_VIEW_FACING, BEYAZ)
            tx.pose.position = Point(x=x, y=y, z=1.6)
            tx.scale.z = 0.5
            ust = [f'uav_{d} {"indi" if du == "indi" else "geliyor"}' for d, (uu, du) in self.hedef.items()
                   if uu == u and du in ('alcaliyor', 'bekliyor', 'iniyor', 'indi')]
            tx.text = f"{u} (tag {u[-1]}){' lider' if k == 0 else ''}" + (f" | {ust[0]}" if ust else '')
            arr.markers.append(tx)
            if len(self.ugv_trail[u]) > 1:
                ln = self.marker('ugv_iz', k, Marker.LINE_STRIP, col, 0.6)
                ln.scale.x = 0.1
                ln.points = list(self.ugv_trail[u])
                arr.markers.append(ln)
        lead = self.ugvs[0] if self.ugvs else None
        if lead in self.ugv_pose:                       # takipcilerin olmasi gereken yer
            x, y, yaw = self.ugv_pose[lead]
            c, s = math.cos(yaw), math.sin(yaw)
            for k, u in enumerate(self.ugvs[1:]):
                off = self.slot_of.get(u, self.ugv_off[k] if k < len(self.ugv_off) else None)
                if off is None:
                    continue
                ox, oy = off
                sx, sy = x + c * ox - s * oy, y + s * ox + c * oy
                sl = self.marker('ugv_slot', k, Marker.CYLINDER, SARI, 0.7)
                sl.pose.position = Point(x=sx, y=sy, z=0.05)
                sl.scale.x = sl.scale.y = 0.25
                sl.scale.z = 0.1
                arr.markers.append(sl)
                gl = self.marker('ugv_slot_yol', k, Marker.LINE_LIST, SARI, 0.6)   # arac -> yeri (uzaksa)
                gl.scale.x = 0.05
                if u in self.ugv_pose and math.hypot(self.ugv_pose[u][0] - sx, self.ugv_pose[u][1] - sy) > 0.5:
                    gl.points = [Point(x=self.ugv_pose[u][0], y=self.ugv_pose[u][1], z=0.1), Point(x=sx, y=sy, z=0.1)]
                else:
                    gl.action = Marker.DELETE
                arr.markers.append(gl)

    # ---- girdiler -----------------------------------------------------------------
    def on_state(self, m):
        self.state[m.id] = m
        tr = self.trail[m.id]
        if not tr or math.hypot(m.p.x - tr[-1].x, m.p.y - tr[-1].y) + abs(m.p.z - tr[-1].z) > 1.0:
            tr.append(Point(x=m.p.x, y=m.p.y, z=m.p.z))
            del tr[:-3000]

    def on_event(self, m):
        parts = m.data.split()
        if len(parts) >= 2 and parts[1] == 'ugv_near' and parts[0].startswith('uav_'):
            k = int(parts[0][4:])
            L = self.state.get(k)
            if L is not None:
                d = float(parts[2]) if len(parts) > 2 else float('nan')
                self.descent[k] = (L.p.x, L.p.y, L.p.z, d)

    def on_landing_plan(self, m):
        """suru_gorev.py: '1:45,2:62,...|3:a200_0000:alcaliyor,...'"""
        bat, _, plan = m.data.partition('|')
        self.batarya = {int(k): int(v) for k, v in (x.split(':') for x in bat.split(',') if x)}
        self.hedef = {int(k): (u, d) for k, u, d in (x.split(':') for x in plan.split(',') if x)}

    def on_ugv(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.ugv = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def on_ref(self, src, m):
        e, n = ll_to_enu(m.latitude, m.longitude, DATUM[0], DATUM[1])
        self.ref[src] = (e, n, m.altitude - DATUM[2])

    def on_plan(self, src, m):
        ref = self.ref.get(src)
        if ref is None:
            return
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = m.header.stamp
        for pt in m.points:
            if not pt.transforms:
                continue
            t = pt.transforms[0].translation
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = t.x + ref[0]
            ps.pose.position.y = t.y + ref[1]
            ps.pose.position.z = t.z + ref[2]
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.plan_pub.publish(path)

    def leader(self):
        """suruda kalanlarin bildirdigi lider (cogunluk); veri yoksa baslangictaki"""
        votes = [s.leader_id for i, s in self.state.items()
                 if i not in self.released and s.mode != MODE_SOLO and s.leader_id]
        return max(set(votes), key=votes.count) if votes else self.a.leader

    # ---- cizim --------------------------------------------------------------------
    def on_engel(self, i, m):
        try:
            r = json.loads(m.data)
        except ValueError:
            return
        eski = self.engel.get(i)
        if eski and time.monotonic() - eski[1] < 1.0 and r.get('t', 0.0) < eski[0].get('t', 0.0):
            return                                   # iki kaynak ust uste: yeni olan kazanir
        self.engel[i] = (r, time.monotonic())

    def engel_markers(self, arr):
        """engel noktalari (kirmizi kure) ve drone'dan engele cizgi (aciklama Suru Gorev panelinde)"""
        for i in self.ids:
            r, t = self.engel.get(i, (None, 0.0))
            s = self.state.get(i)
            aktif = bool(r and r.get('var') and time.monotonic() - t < 2.0 and s is not None)
            noktalar = [e['nokta'] for e in (r.get('engeller', []) if aktif else []) if e.get('nokta')]
            for k in range(4):
                sp = self.marker('engel_nokta', i * 10 + k, Marker.SPHERE, KIRMIZI, 0.85)
                ln = self.marker('engel_cizgi', i * 10 + k, Marker.LINE_LIST, KIRMIZI, 0.9)
                if k < len(noktalar):
                    x, y, z = noktalar[k]
                    sp.pose.position = Point(x=x, y=y, z=z)
                    sp.scale.x = sp.scale.y = sp.scale.z = 0.8
                    ln.scale.x = 0.12
                    ln.points = [Point(x=s.p.x, y=s.p.y, z=s.p.z), Point(x=x, y=y, z=z)]
                else:
                    sp.action = Marker.DELETE
                    ln.action = Marker.DELETE
                arr.markers += [sp, ln]
            # engel yazisi RViz'de gosterilmez (Suru Gorev panelinde 'Neden alcalmiyor?'); eskisi silinir
            tx = self.marker('engel_yazi', i, Marker.TEXT_VIEW_FACING, KIRMIZI)
            tx.action = Marker.DELETE
            arr.markers.append(tx)

    def marker(self, ns, mid, mtype, color, alpha=1.0):
        mk = Marker()
        mk.header.frame_id = 'map'
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = ns, mid, mtype, Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.color = rgba(color, alpha)
        return mk

    def publish(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, s in self.state.items():
            solo = s.mode == MODE_SOLO
            col = YESIL if i in self.released else (MOR if solo else (TURUNCU if i == self.leader() else MAVI))
            mk = self.marker('drone', i, Marker.SPHERE, col)
            mk.pose.position = Point(x=s.p.x, y=s.p.y, z=s.p.z)
            mk.scale.x = mk.scale.y = mk.scale.z = 1.0                  # x500 ~0.6 m
            arr.markers.append(mk)
            tx = self.marker('etiket', i, Marker.TEXT_VIEW_FACING, BEYAZ)
            tx.pose.position = Point(x=s.p.x, y=s.p.y + 1.2, z=s.p.z + 1.5)
            tx.scale.z = 1.5
            role = ' (iniste)' if i in self.released else (' (inise ayrildi)' if solo else
                                                           (' lider' if i == self.leader() else ''))
            bat = f'  %{self.batarya[i]}' if i in self.batarya else ''
            hedef = f' -> {self.hedef[i][0]}' if i in self.hedef else ''
            tx.text = f'uav_{i}{role}{bat}{hedef}  {s.p.z:.0f} m'
            arr.markers.append(tx)
            if len(self.trail[i]) > 1:
                ln = self.marker('iz', i, Marker.LINE_STRIP, col, 0.6)
                ln.scale.x = 0.25
                ln.points = list(self.trail[i])
                arr.markers.append(ln)
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'map'
            t.child_frame_id = f'uav_{i}'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = s.p.x, s.p.y, s.p.z
            t.transform.rotation.z = math.sin(s.psi / 2.0)
            t.transform.rotation.w = math.cos(s.psi / 2.0)
            self.tf.sendTransform(t)
        links = self.marker('baglanti', 0, Marker.LINE_LIST, SARI, 0.7)
        links.scale.x = 0.15
        for c, s in self.state.items():
            if c in self.released or s.mode == MODE_SOLO:
                continue
            for p in s.parents:
                if p in self.state and p not in self.released:
                    links.points += [Point(x=self.state[p].p.x, y=self.state[p].p.y, z=self.state[p].p.z),
                                     Point(x=s.p.x, y=s.p.y, z=s.p.z)]
        if not links.points:
            links.action = Marker.DELETE
        arr.markers.append(links)
        if self.ugv is not None:                # liderin gozlem noktasi ve alcalma cemberi
            x, y, yaw = self.ugv
            ox, oy = x + self.a.observe_right * math.sin(yaw), y - self.a.observe_right * math.cos(yaw)
            tg = self.marker('hedef', 0, Marker.CYLINDER, TURUNCU, 0.8)
            tg.pose.position = Point(x=ox, y=oy, z=0.5)
            tg.scale.x = tg.scale.y = 2.0
            tg.scale.z = 1.0
            arr.markers.append(tg)
            ring = self.marker('hedef', 1, Marker.LINE_STRIP, TURUNCU, 0.5)
            ring.scale.x = 0.8
            r = self.a.descend_distance                 # alcalma lider - UGV yatay uzakligiyla baslar
            ring.points = [Point(x=x + r * math.cos(k * math.pi / 36), y=y + r * math.sin(k * math.pi / 36), z=0.5)
                           for k in range(73)]
            arr.markers.append(ring)
            rt = self.marker('hedef', 2, Marker.TEXT_VIEW_FACING, TURUNCU)
            rt.pose.position = Point(x=x, y=y + r + 4.0, z=1.0)
            rt.scale.z = 1.5
            rt.text = f"inis baslama cemberi: UGV'ye {r:g} m"
            arr.markers.append(rt)
        for k, (x, y, z, d) in self.descent.items():
            dm = self.marker('alcalma', 2 * k, Marker.CUBE, SARI)
            dm.pose.position = Point(x=x, y=y, z=z)
            dm.scale.x = dm.scale.y = dm.scale.z = 1.0
            arr.markers.append(dm)
            dt = self.marker('alcalma', 2 * k + 1, Marker.TEXT_VIEW_FACING, SARI)
            dt.pose.position = Point(x=x, y=y - 2.0, z=z)
            dt.scale.z = 1.5
            dt.text = f'uav_{k} alcalmaya basladi ({d:.0f} m kala)'
            arr.markers.append(dt)
        for k, (u, durum) in self.hedef.items():       # inise ayrilan / inen drone -> hedef UGV'si
            s = self.state.get(k)
            ln = self.marker('inis_hedefi', k, Marker.LINE_LIST, MOR, 0.8)
            ln.scale.x = 0.3
            if s is not None and u in self.ugv_pose and durum in ('alcaliyor', 'bekliyor', 'iniyor'):
                x, y, _ = self.ugv_pose[u]
                ln.points = [Point(x=s.p.x, y=s.p.y, z=s.p.z), Point(x=x, y=y, z=0.8)]
            else:
                ln.action = Marker.DELETE
            arr.markers.append(ln)
        L = self.state.get(self.leader())
        if self.status and L is not None:
            st = self.marker('durum', 0, Marker.TEXT_VIEW_FACING, BEYAZ)
            st.pose.position = Point(x=L.p.x, y=L.p.y + 16.0, z=L.p.z + 5.0)
            st.scale.z = 5.0
            st.text = self.status
            arr.markers.append(st)
        self.ugv_markers(arr)
        self.engel_markers(arr)
        self.pub.publish(arr)


def main():
    ap = argparse.ArgumentParser(description='Suruyu RViz icin yayinlar')
    ap.add_argument('--n', type=int, default=5)
    ap.add_argument('--leader', type=int, default=1)
    ap.add_argument('--graph', default='wing')
    ap.add_argument('--descend-distance', type=float, default=30.0)
    ap.add_argument('--observe-right', type=float, default=0.0)
    ap.add_argument('--ugv-ns', default='/a200_0000')
    ap.add_argument('--ugv', default='', help='UGV surusu: "a200_0000,a200_0001,a200_0002" (ilki lider)')
    ap.add_argument('--ugv-offsets', default='-2:1;-2:-1', help='takipci ofsetleri "x:y;x:y" [m]')
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=['suru_rviz'] + ros_args)
    node = SuruRviz(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
