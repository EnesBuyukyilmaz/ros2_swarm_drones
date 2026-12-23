#!/usr/bin/env python3
"""
Egim bekcisi: UGV'lerin egimini IMU yonelimlerinden izler, inise uygun olup olmadigini bildirir.

Her UGV icin <ns>/sensors/imu_0/data (sensor_msgs/Imu) yoneliminden yatayla aci (roll/pitch birlesik,
govde z ekseninin dikeyle acisi) hesaplanir, ortalama_sure (1 s) penceresinde ortalanir (hizlanma /
tumsek sarsintilari tek basina kesmesin):
  egim > esik (10 derece)                 -> inise UYGUN DEGIL
  egim < geri_esik (7 derece) donus_sure (2 s) boyunca -> yeniden UYGUN
Yayinlar (UGV basina):
  <ns>/inis_uygun  std_msgs/Bool     kalici (transient_local) + 2 Hz; drone_mission dinler: uygun degilse
                                     inis baslamaz / iptal edilir, drone hover_height'ta (15 m) UGV'yi
                                     izleyerek bekler
  <ns>/egim        std_msgs/Float64  [derece], 2 Hz
  <ns>/imu_aci     geometry_msgs/Vector3  x roll, y pitch, z yaw [derece], 2 Hz (panel)
IMU verisi gelmeyen UGV uygun sayilir (eski davranis); durum degisince loglanir. Esikler calisirken
degistirilebilir (duz arazide denemek icin): ros2 param set /egim_bekci esik 1.0

    ros2 run move_drone egim_bekci.py --ros-args -p "ugvs:=[a200_0000, a200_0001, a200_0002]"
"""
import collections
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3
from std_msgs.msg import Bool, Float64


class EgimBekci(Node):
    def __init__(self):
        super().__init__('egim_bekci')
        ugvs = self.declare_parameter('ugvs', ['a200_0000']).value
        self.esik = self.declare_parameter('esik', 10.0).value
        self.geri_esik = self.declare_parameter('geri_esik', 7.0).value
        self.ort_sure = self.declare_parameter('ortalama_sure', 1.0).value
        self.donus_sure = self.declare_parameter('donus_sure', 2.0).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.u = {}
        for ns in ugvs:
            ns = ns.strip('/')
            self.u[ns] = {'ornek': collections.deque(), 'uygun': True, 'duz_bas': None, 'egim': None,
                          'pub': self.create_publisher(Bool, f'/{ns}/inis_uygun', latched),
                          'egim_pub': self.create_publisher(Float64, f'/{ns}/egim', 10),
                          'aci_pub': self.create_publisher(Vector3, f'/{ns}/imu_aci', 10), 'rp': None}
            self.create_subscription(Imu, f'/{ns}/sensors/imu_0/data',
                                     lambda m, ns=ns: self.on_imu(ns, m), qos_profile_sensor_data)
            self.u[ns]['pub'].publish(Bool(data=True))
        self.create_timer(0.5, self.yayinla)
        self.get_logger().info(f'egim bekcisi: {list(self.u)}, inise uygun degil > {self.esik:g} derece '
                               f'(geri donus < {self.geri_esik:g} derece, {self.donus_sure:g} s)')

    def on_imu(self, ns, m):
        q = m.orientation
        if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            return
        # govde z ekseninin dunya z'si ile acisi: cos = 1 - 2(x^2 + y^2)
        c = max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))
        roll = math.degrees(math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))))
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.u[ns]['rp'] = (roll, pitch, yaw)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9     # IMU damgasi (sim zamani)
        u = self.u[ns]
        u['ornek'].append((t, math.degrees(math.acos(c))))
        while u['ornek'] and (t - u['ornek'][0][0] > self.ort_sure or t < u['ornek'][0][0]):
            u['ornek'].popleft()
        egim = sum(e for _, e in u['ornek']) / len(u['ornek'])
        # esikler calisirken degistirilebilir: ros2 param set /egim_bekci esik 3.0
        self.esik = self.get_parameter('esik').value
        self.geri_esik = min(self.get_parameter('geri_esik').value, self.esik)
        u['egim'] = egim
        if u['uygun'] and egim > self.esik:
            u['uygun'] = False
            u['duz_bas'] = None
            self.get_logger().warn(f'{ns}: egim {egim:.1f} derece > {self.esik:g} -> INISE UYGUN DEGIL '
                                   '(drone\'lar 15 m\'de bekler)')
            u['pub'].publish(Bool(data=False))
        elif not u['uygun']:
            if egim < self.geri_esik:
                if u['duz_bas'] is None:
                    u['duz_bas'] = t
                elif t - u['duz_bas'] >= self.donus_sure:
                    u['uygun'] = True
                    self.get_logger().info(f'{ns}: egim {egim:.1f} derece -> inise yeniden UYGUN')
                    u['pub'].publish(Bool(data=True))
            else:
                u['duz_bas'] = None

    def yayinla(self):
        for u in self.u.values():
            u['pub'].publish(Bool(data=u['uygun']))
            if u['egim'] is not None:
                u['egim_pub'].publish(Float64(data=u['egim']))
            if u['rp'] is not None:
                u['aci_pub'].publish(Vector3(x=u['rp'][0], y=u['rp'][1], z=u['rp'][2]))


def main():
    rclpy.init()
    n = EgimBekci()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if rclpy.ok():
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
