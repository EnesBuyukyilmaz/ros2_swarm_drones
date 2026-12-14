#!/usr/bin/env python3
"""
Tag secici: ic ice tag'li pad'de buyuk ya da kucuk tag'in pozunu secer (suru_kamera.launch.py calistirir).

Pad'de tagCustom48h12 buyuk tag (ID 0/1/2, kare 0.594 m) ve ortasinda ayni yonde kucuk tag (ID +100,
kare 0.1188 m) var; ikisinin merkezi ayni: pad merkezi. Gazebo testinde (1280x720, decimate 2)
buyuk tag 15 m'den 1.0 m'ye, kucuk tag 2.0 m'den 0.5 m'ye kadar okundu.

Her drone'un apriltag_node'u TF'i /uav_<k>/tf_ham'a yazar (buyuk: landing_pad_link[_i], kucuk:
landing_pad_small_link[_i]). Bu node /uav_<k>/tf'e her pad icin tek bir donusum yazar, adi buyuk tag'in
frame'i (MATLAB sunucusu ve digerleri degismeden kullanir):
  kucuk tag goruluyor ve kameraya < yakin_esik (2.0 m) -> kucuk tag (yakinda daha hassas, tam inise
      kadar kadrajda kalir); bir kez gecince uzak_esik'e (2.3 m) kadar kucukte kalir (titreme olmasin)
  degilse buyuk tag goruluyorsa -> buyuk tag
  yalnizca kucuk goruluyorsa (cok yakinda buyuk kadraja sigmaz) -> kucuk tag
Secim degisince loglanir.

    ros2 run move_drone tag_secici.py --ros-args -p "drones:=[3, 2, 5]"
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

BUYUK = ['landing_pad_link', 'landing_pad_link_1', 'landing_pad_link_2']
KUCUK = ['landing_pad_small_link', 'landing_pad_small_link_1', 'landing_pad_small_link_2']


class TagSecici(Node):
    def __init__(self):
        super().__init__('tag_secici')
        drones = self.declare_parameter('drones', [1]).value
        self.yakin = self.declare_parameter('yakin_esik', 2.0).value
        self.uzak = self.declare_parameter('uzak_esik', 2.3).value
        self.kucukte = {}                          # (k, pad) -> kucuk tag kullaniliyor mu
        self.pub = {}
        for k in drones:
            self.pub[k] = self.create_publisher(TFMessage, f'/uav_{k}/tf', 100)
            self.create_subscription(TFMessage, f'/uav_{k}/tf_ham', lambda m, k=k: self.on_tf(k, m), 100)
        self.get_logger().info(f'tag secici: uav_{drones}, kucuk tag < {self.yakin:g} m (geri donus > {self.uzak:g} m)')

    def on_tf(self, k, msg):
        gelen = {t.child_frame_id: t for t in msg.transforms}
        out = TFMessage()
        for p, (b, s) in enumerate(zip(BUYUK, KUCUK)):
            tb, ts = gelen.get(b), gelen.get(s)
            if tb is None and ts is None:
                continue
            key = (k, p)
            once = self.kucukte.get(key, False)
            if ts is not None:
                d = math.sqrt(ts.transform.translation.x ** 2 + ts.transform.translation.y ** 2
                              + ts.transform.translation.z ** 2)
                kucuk = tb is None or d < (self.uzak if once else self.yakin)
            else:
                kucuk = False
            if kucuk != once:
                self.kucukte[key] = kucuk
                self.get_logger().info(f'uav_{k} {b}: {"KUCUK" if kucuk else "BUYUK"} tag kullaniliyor')
            t = ts if kucuk else tb
            t.child_frame_id = b
            out.transforms.append(t)
        if out.transforms:
            self.pub[k].publish(out)


def main():
    rclpy.init()
    n = TagSecici()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if rclpy.ok():
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
