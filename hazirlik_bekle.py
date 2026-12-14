#!/usr/bin/env python3
"""
gorev.sh icin: UGV lokalizasyonu ve Nav2 hazir olana kadar bekler (tek surec, tek ROS baglantisi).
  - verilen Odometry topic'lerinin her birinden en az bir mesaj (EKF'ler saati almis, calisiyor)
  - Nav2 bt_navigator 'active' (lifecycle)
15 s'de bir ne beklendigini yazar. Cikis kodu: 0 hepsi hazir, 1 zaman asimi.
    python3 hazirlik_bekle.py --sure 240 /a200_0000/odometry/local /a200_0000/odometry/global ...
"""
import argparse
import sys
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('topics', nargs='+')
    ap.add_argument('--sure', type=float, default=240.0)
    ap.add_argument('--nav2', default='/a200_0000/bt_navigator')
    a = ap.parse_args()

    rclpy.init()
    n = rclpy.create_node('hazirlik_bekle')
    gelen = set()
    for t in a.topics:
        n.create_subscription(Odometry, t, lambda m, t=t: gelen.add(t), 10)
    cli = n.create_client(GetState, a.nav2 + '/get_state')
    nav2 = False
    fut = None
    t0 = time.monotonic()
    rapor = 0.0
    while time.monotonic() - t0 < a.sure:
        rclpy.spin_once(n, timeout_sec=0.2)
        if not nav2:
            if fut is None and cli.service_is_ready():
                fut = cli.call_async(GetState.Request())
                fut_t = time.monotonic()
            elif fut is not None and fut.done():
                r = fut.result()
                nav2 = r is not None and r.current_state.label == 'active'
                fut = None
            elif fut is not None and time.monotonic() - fut_t > 2.0:   # yanit kayboldu (yuk): yeniden sor
                cli.remove_pending_request(fut)
                fut = None
        eksik = [t for t in a.topics if t not in gelen]
        if not eksik and nav2:
            print(f'      UGV lokalizasyonu ve Nav2 hazir ({time.monotonic() - t0:.0f} s).', flush=True)
            return 0
        if time.monotonic() - t0 >= rapor:
            rapor += 15.0
            bek = [f'{t} verisi' for t in eksik] + ([] if nav2 else ['Nav2 (bt_navigator active)'])
            print(f'      ... {time.monotonic() - t0:3.0f} s, bekleniyor: ' + ', '.join(bek), flush=True)
    eksik = [t for t in a.topics if t not in gelen]
    print('[x] Hazirlik zaman asimi: ' + ', '.join(eksik + ([] if nav2 else ['Nav2'])), flush=True)
    return 1


if __name__ == '__main__':
    sys.exit(main())
