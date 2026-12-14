#!/usr/bin/env python3
"""Nav2 /a200_0000/plan mesajini MATLAB'in okuyacagi JSON'a kaydeder.

MATLAB'da ROS Toolbox olmadigi icin kopru bu dosya: ugv.loadNavPlan okur.

Kullanim:
  # Siradaki /plan mesajini bekle (robota Nav2 hedefi verildiginde gelir)
  python3 tools/record_plan.py

  # Robotu oynatmadan planner'a rota hesaplat; planner_server sonucu /plan'a
  # da yayinlar, kaydedilen yine topic'ten gelen mesajdir
  python3 tools/record_plan.py --goal 480 -144.3

Cikti (varsayilan data/plan_latest.json):
  {"frame_id": "map", "stamp": <s>, "poses": [[x, y, z, yaw], ...]}
"""

import argparse
import json
import math
import os
import time

import rclpy
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/a200_0000/plan')
    ap.add_argument('--goal', nargs=2, type=float, metavar=('X', 'Y'),
                    help='map frame hedefi; verilirse compute_path_to_pose cagrilir')
    ap.add_argument('--action', default='/a200_0000/compute_path_to_pose')
    ap.add_argument('--timeout', type=float, default=60.0)
    ap.add_argument('--out', default=os.path.join(here, 'data', 'plan_latest.json'))
    args = ap.parse_args()

    rclpy.init()
    node = Node('record_plan')
    got = []
    node.create_subscription(Path, args.topic, got.append, 10)

    if args.goal:
        client = ActionClient(node, ComputePathToPose, args.action)
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit(f'{args.action} bulunamadi; Nav2 calisiyor mu?')
        # Abonelik kurulsun, yoksa planner'in yayinladigi mesaj kacabilir.
        t_end = time.time() + 1.0
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x, goal.goal.pose.position.y = args.goal
        goal.goal.pose.orientation.w = 1.0
        goal.use_start = False          # baslangic = robotun o anki konumu
        goal.planner_id = 'GridBased'
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future)
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(node, result)
        code = result.result().result.error_code
        if code != 0:
            raise SystemExit(f'Planlama basarisiz, error_code={code}')

    t0 = time.time()
    while not got and time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        raise SystemExit(f'{args.timeout:.0f} s icinde {args.topic} mesaji gelmedi.')

    msg = got[-1]
    data = {
        'frame_id': msg.header.frame_id,
        'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
        'topic': args.topic,
        'poses': [[p.pose.position.x, p.pose.position.y, p.pose.position.z, yaw_of(p.pose.orientation)]
                  for p in msg.poses],
    }
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump(data, f)

    P = data['poses']
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(P, P[1:]))
    print(f'{len(P)} poz, {length:.1f} m, frame={data["frame_id"]} -> {args.out}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
