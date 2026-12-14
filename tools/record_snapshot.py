#!/usr/bin/env python3
"""Drone + AprilTag + UGV yolu icin tek bir anlik kayit (MATLAB icin JSON).

Ayni anda sunlari toplar:
  drone   : /uav_1/fmu/out/vehicle_local_position_v1  (PX4 yerel NED + heading + ref_lat/lon/alt)
  tag     : /tf  camera_link -> landing_pad_link       (AprilTag, OPTIK frame'de)
  ugv     : /a200_0000/odometry/global                  (UGV'nin kendi map konumu, IMU yaw'i)
  path    : /a200_0000/plan                             (Nav2 yolu, map frame)
  mod     : /a200_0000/controller_selector              (FollowPath = 1.0, FollowPathPrecise = 0.5 m/s)
  truth   : Gazebo pozlari (yalnizca simulasyonda, dogrulama icin)

Kullanim:
  python3 tools/record_snapshot.py --goal 480 -144.3   # planner'a rota hesaplat (UGV hareket etmez)
  python3 tools/record_snapshot.py --start -9.48 -8.27 --goal 1.61 -2.13   # UGV'ye verilmis yolu yeniden uret
  python3 tools/record_snapshot.py                     # UGV'ye verilen siradaki Nav2 hedefinin yolunu bekle

Cikti: data/snapshot_latest.json  (ugv.loadSnapshot okur)
"""

import argparse
import json
import math
import os
import time

import rclpy
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry, Path
from px4_msgs.msg import VehicleLocalPosition
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

SPEEDS = {'FollowPath': 1.0, 'FollowPathPrecise': 0.5}


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def gazebo_truth(world):
    """Simulasyon dogrulamasi: drone, UGV ve pad'in dunya pozlari (map = world)."""
    try:
        from gz.transport13 import Node as GzNode
        from gz.msgs10.pose_v_pb2 import Pose_V
    except ImportError:
        return None
    got = []
    node = GzNode()
    node.subscribe(Pose_V, f'/world/{world}/pose/info', got.append)
    t0 = time.time()
    while not got and time.time() - t0 < 3.0:
        time.sleep(0.05)
    if not got:
        return None
    poses = {p.name: p for p in got[-1].pose}

    def pose(name):
        p = poses.get(name)
        if p is None:
            return None
        return {'xyz': [p.position.x, p.position.y, p.position.z], 'yaw': yaw_of(p.orientation)}

    out = {'drone': pose('x500_gimbal_0'), 'ugv': pose('a200_0000/robot')}
    pad = poses.get('base_link_fixed_joint_lump__landing_pad_link_visual_3')   # UGV modeline gore
    if out['ugv'] and pad:
        u, c, s = out['ugv'], math.cos(out['ugv']['yaw']), math.sin(out['ugv']['yaw'])
        out['pad'] = [u['xyz'][0] + c * pad.position.x - s * pad.position.y,
                      u['xyz'][1] + s * pad.position.x + c * pad.position.y,
                      u['xyz'][2] + pad.position.z]
    return out


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goal', nargs=2, type=float, metavar=('X', 'Y'))
    ap.add_argument('--start', nargs=2, type=float, metavar=('X', 'Y'),
                    help='--goal ile birlikte: rotayi bu noktadan hesapla (verilmezse UGV\'nin '
                         'o anki konumu). /plan latched olmadigi icin UGV\'ye daha once verilmis '
                         'bir yolu ayni baslangic/hedefle yeniden uretmeye yarar.')
    ap.add_argument('--timeout', type=float, default=60.0)
    ap.add_argument('--tag-max-age', type=float, default=0.5, help='Bundan eski tag olcumu "gorunmuyor" sayilir [s]')
    ap.add_argument('--world', default='baylands')
    ap.add_argument('--out', default=os.path.join(here, 'data', 'snapshot_latest.json'))
    args = ap.parse_args()

    rclpy.init()
    node = Node('record_snapshot', parameter_overrides=[Parameter('use_sim_time', value=True)])
    st = {'lp': None, 'tag': None, 'odom': None, 'plan': None, 'ctrl': None}

    node.create_subscription(VehicleLocalPosition, '/uav_1/fmu/out/vehicle_local_position_v1',
                             lambda m: st.__setitem__('lp', m), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/a200_0000/odometry/global', lambda m: st.__setitem__('odom', m), 10)
    node.create_subscription(Path, '/a200_0000/plan', lambda m: st.__setitem__('plan', m), 10)
    node.create_subscription(
        String, '/a200_0000/controller_selector', lambda m: st.__setitem__('ctrl', m.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

    def on_tf(msg):
        for t in msg.transforms:
            if t.child_frame_id == 'landing_pad_link' and t.header.frame_id == 'camera_link':
                st['tag'] = t
    node.create_subscription(TFMessage, '/tf', on_tf, 50)

    def spin_for(sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)

    spin_for(1.5)   # kesif + latched controller_selector

    if args.goal:
        client = ActionClient(node, ComputePathToPose, '/a200_0000/compute_path_to_pose')
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit('compute_path_to_pose bulunamadi; Nav2 calisiyor mu?')
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x, goal.goal.pose.position.y = args.goal
        goal.goal.pose.orientation.w = 1.0
        goal.use_start = args.start is not None
        if args.start:
            goal.start.header.frame_id = 'map'
            goal.start.pose.position.x, goal.start.pose.position.y = args.start
            goal.start.pose.orientation.w = 1.0
        goal.planner_id = 'GridBased'
        st['plan'] = None
        f = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, f)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(node, r)
        if r.result().result.error_code != 0:
            raise SystemExit(f'Planlama basarisiz, error_code={r.result().result.error_code}')

    t0 = time.time()
    while time.time() - t0 < args.timeout and not (st['lp'] and st['odom'] and st['plan']):
        rclpy.spin_once(node, timeout_sec=0.05)
    missing = [k for k in ('lp', 'odom', 'plan') if st[k] is None]
    if missing:
        raise SystemExit(f'Gelmeyen veri: {missing}')
    spin_for(0.3)   # en taze drone/tag/ugv degerleri

    now = node.get_clock().now().nanoseconds * 1e-9
    lp, odom, plan, tag = st['lp'], st['odom'], st['plan'], st['tag']
    tag_age = now - stamp_s(tag.header) if tag else None
    ctrl = st['ctrl'] or 'FollowPath'

    snap = {
        'stamp': now,
        'drone': {
            'ned': [lp.x, lp.y, lp.z], 'vel_ned': [lp.vx, lp.vy, lp.vz], 'heading': lp.heading,
            'xy_valid': bool(lp.xy_valid), 'z_valid': bool(lp.z_valid),
            'ref': {'lat': lp.ref_lat, 'lon': lp.ref_lon, 'alt': float(lp.ref_alt), 'valid': bool(lp.xy_global)},
        },
        'tag': {
            'visible': tag is not None and tag_age is not None and tag_age <= args.tag_max_age,
            'age': tag_age,
            'frame': 'camera_link (icerik optik: x sag, y asagi, z ileri)',
            't_opt': [tag.transform.translation.x, tag.transform.translation.y, tag.transform.translation.z] if tag else None,
            'q_opt': [tag.transform.rotation.w, tag.transform.rotation.x,
                      tag.transform.rotation.y, tag.transform.rotation.z] if tag else None,
        },
        'ugv_self': {
            'frame': odom.header.frame_id,
            'xy': [odom.pose.pose.position.x, odom.pose.pose.position.y],
            'yaw': yaw_of(odom.pose.pose.orientation),     # map ENU, IMU kaynakli
        },
        'ugv_mode': {'controller': ctrl, 'speed': SPEEDS.get(ctrl, 1.0), 'landing': ctrl == 'FollowPathPrecise'},
        'plan': {
            'frame_id': plan.header.frame_id, 'stamp': stamp_s(plan.header),
            'poses': [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in plan.poses],
        },
        'truth': gazebo_truth(args.world),
    }

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump(snap, f)

    d = snap['drone']
    print(f"drone NED ({d['ned'][0]:.2f}, {d['ned'][1]:.2f}, {d['ned'][2]:.2f})  heading {math.degrees(d['heading']):.1f} deg")
    print(f"tag: {'GORUNUYOR' if snap['tag']['visible'] else 'gorunmuyor'}"
          + (f"  t_opt={[round(v, 3) for v in snap['tag']['t_opt']]}  yas {tag_age:.2f} s" if tag else ''))
    print(f"ugv (kendi): {[round(v, 2) for v in snap['ugv_self']['xy']]}  yaw {math.degrees(snap['ugv_self']['yaw']):.1f} deg")
    print(f"yol: {len(snap['plan']['poses'])} poz  mod: {ctrl} -> {snap['ugv_mode']['speed']} m/s")
    print(f"truth: {'var' if snap['truth'] else 'yok'}  ->  {args.out}")
    rclpy.shutdown()


if __name__ == '__main__':
    main()
