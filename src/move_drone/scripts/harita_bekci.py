#!/usr/bin/env python3
"""
Harita bekcisi: map_server'in aktif oldugundan emin olur (sistem.launch.py calistirir).

Kalabalik baslangicta (bircok node ayni anda kesfediliyor) map_server 'configure' cevabini
lifecycle_manager_map'e gonderemeyebiliyor ("failed to send response ... (timeout)"). Yonetici
cevabi sonsuza kadar bekler, map_server 'inactive' kalir: /map yayinlanmaz, RViz'de harita
gorunmez, global costmap haritasiz kalir (Nav2 yollari yol haritasini bilmeden cizer).

Bu node map_server'in durumunu yoklar; 'inactive' ya da 'unconfigured' durumda takili
kaldigini gorurse (iki yoklama arka arkaya, arada >= 'stuck_time' s) eksik gecisleri kendisi
yapar. Harita aktif olunca kapanir.

    ros2 run move_drone harita_bekci.py --ros-args -p node:=/a200_0000/map_server
"""
import time

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node


class HaritaBekci(Node):
    def __init__(self):
        super().__init__('harita_bekci')
        self.target = self.declare_parameter('node', '/a200_0000/map_server').value
        self.stuck_time = self.declare_parameter('stuck_time', 8.0).value
        self.give_up = self.declare_parameter('give_up', 180.0).value
        self.get = self.create_client(GetState, self.target + '/get_state')
        self.change = self.create_client(ChangeState, self.target + '/change_state')

    def call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    def state(self):
        r = self.call(self.get, GetState.Request())
        return r.current_state.label if r else None

    def transition(self, tid, name):
        req = ChangeState.Request()
        req.transition.id = tid
        r = self.call(self.change, req, 10.0)
        ok = bool(r and r.success)
        self.get_logger().warn(f'{self.target}: {name} {"yapildi" if ok else "BASARISIZ"}')
        return ok

    def run(self):
        t0 = time.monotonic()
        seen = {}                                   # durum -> ilk goruldugu an
        while rclpy.ok() and time.monotonic() - t0 < self.give_up:
            s = self.state()
            now = time.monotonic()
            if s == 'active':
                self.get_logger().info(f'{self.target} aktif: harita yayinda.')
                return
            if s in ('inactive', 'unconfigured'):
                first = seen.setdefault(s, now)
                if now - first >= self.stuck_time:     # normal acilis bu kadar surmez: takildi
                    self.get_logger().warn(f'{self.target} {now - first:.0f} s\'dir {s}: lifecycle yoneticisi '
                                           'takilmis, gecisler buradan yapiliyor.')
                    if s == 'unconfigured' and not self.transition(Transition.TRANSITION_CONFIGURE, 'configure'):
                        seen.clear()
                        continue
                    self.transition(Transition.TRANSITION_ACTIVATE, 'activate')
                    seen.clear()
                    continue
            else:
                seen.clear()
            time.sleep(2.0)
        self.get_logger().error(f'{self.target} {self.give_up:.0f} s icinde aktif olmadi.')


def main():
    rclpy.init()
    node = HaritaBekci()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
