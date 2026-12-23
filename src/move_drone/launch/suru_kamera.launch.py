"""
Suru kameralari: her drone'un (x500_gimbal) kamera goruntusu ROS'a, gimbal'i nadire (asagi);
inecek drone'larda ayrica AprilTag (ic ice tag: buyuk + ortasinda kucuk, bkz. tag_secici.py).

drone uav_<k> = Gazebo modeli x500_gimbal_<k-1> (suru_px4.sh: instance k-1, MAV_SYS_ID k):
  /uav_<k>/image_raw, /uav_<k>/camera_info     kamera (Gazebo -> ROS): inecekler ('tag_drones') 30 Hz, digerleri 15 Hz
  /uav_<k>/mesafe/{asagi,ileri,yatay,yukari}   mesafe sensorleri (LaserScan): asagi, 45 derece ileri-asagi,
                                               360 derece yatay halka, yukari; formation_agent ve
                                               drone_mission engel icin (move_drone/engel.hpp)
  /uav_<k>/gps                                 drone'un ham GPS'i (NavSatFix, PX4 EKF'sinden bagimsiz):
                                               drone_mission inis sonrasi UGV ustunde mi kontrolu
  gimbal_uav_<k>                               gimbal_gazebo_node: kamerayi asagida tutar
  /uav_<k>/detections                          AprilTag tespitleri (yalnizca 'tag_drones')
  /uav_<k>/tf_ham                              apriltag: camera_link -> buyuk ve kucuk tag frame'leri
  /uav_<k>/tf                                  tag_secici: pad basina tek donusum (2 m'den yakinda kucuk
                                               tag), adi buyuk tag'in frame'i (MATLAB sunucusu buradan)
Pad'ler tagCustom48h12: buyuk tag ID 0/1/2 (kare 0.594 m) -> landing_pad_link (lider UGV),
landing_pad_link_1, landing_pad_link_2 (takipciler); ortadaki kucuk tag ID +100 (kare 0.1188 m) ->
landing_pad_small_link[_1/_2]. Diger ayarlar (decimate vb.) config/tags.yaml'dan. Kamera frame'i her
drone'da 'camera_link' (model.sdf); TF'ler drone basina ayri topic'te oldugu icin karismaz.

    ros2 launch move_drone suru_kamera.launch.py drones:=1,2,3,4,5 tag_drones:=3,5,2
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TAG_FRAMES = {0: 'landing_pad_link', 1: 'landing_pad_link_1', 2: 'landing_pad_link_2'}
MESAFE = ('asagi', 'ileri', 'yatay', 'yukari')        # mesafe sensorleri (model.sdf mesafe_link)
KUCUK_FARK = 100                                       # kucuk tag ID = buyuk + 100
BUYUK_KARE, KUCUK_KARE = 0.594, 0.1188                 # algilama karesi kenari [m]
KAMERA_HZ_DIGER = 15.0                                 # inmeyen drone'larin kamerasi [Hz] (inenler: model.sdf, 30)


def flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flatten(v, f'{prefix}{k}.'))
        else:
            out[f'{prefix}{k}'] = v
    return out


def ids(text):
    return [int(x) for x in text.replace(' ', '').split(',') if x]


def setup(context):
    world = LaunchConfiguration('world').perform(context)
    drones = ids(LaunchConfiguration('drones').perform(context))
    tag_drones = ids(LaunchConfiguration('tag_drones').perform(context))
    tag_ids = ids(LaunchConfiguration('tag_ids').perform(context))
    sim = {'use_sim_time': True}

    tags_yaml = os.path.join(get_package_share_directory('move_drone'), 'config', 'tags.yaml')
    base = flatten(yaml.safe_load(open(tags_yaml))['x500']['apriltag_node']['ros__parameters'])
    kucuk = [i + KUCUK_FARK for i in tag_ids]
    base.update({'family': 'Custom48h12', 'size': BUYUK_KARE, 'tag.ids': tag_ids + kucuk,
                 'tag.frames': [TAG_FRAMES[i] for i in tag_ids]
                 + [TAG_FRAMES[i].replace('landing_pad', 'landing_pad_small') for i in tag_ids],
                 'tag.sizes': [BUYUK_KARE] * len(tag_ids) + [KUCUK_KARE] * len(kucuk)})

    nodes = []
    for k in drones:
        model = f'x500_gimbal_{k - 1}'
        cam = f'/world/{world}/model/{model}/link/camera_link/sensor/camera'
        gimbal = [f'/model/{model}/command/gimbal_{ax}' for ax in ('roll', 'pitch', 'yaw')]
        mes = f'/world/{world}/model/{model}/link/mesafe_link/sensor'      # mesafe sensorleri
        gps = f'/world/{world}/model/{model}/link/base_link/sensor/navsat_sensor/navsat'   # ham GPS (EKF degil)
        # kamera Gazebo -> ROS, gimbal komutlari ROS -> Gazebo (drone basina ayri kopru: goruntuler paralel)
        nodes.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name=f'kamera_koprusu_uav_{k}', output='log',
            arguments=[f'{cam}/image@sensor_msgs/msg/Image[gz.msgs.Image',
                       f'{cam}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
                      + [f'{g}@std_msgs/msg/Float64]gz.msgs.Double' for g in gimbal]
                      + [f'{mes}/mesafe_{y}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' for y in MESAFE]
                      + [f'{gps}@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat'],
            remappings=[(f'{cam}/image', f'/uav_{k}/image_raw'), (f'{cam}/camera_info', f'/uav_{k}/camera_info')]
                       + [(f'{mes}/mesafe_{y}/scan', f'/uav_{k}/mesafe/{y}') for y in MESAFE]
                       + [(gps, f'/uav_{k}/gps')],
            parameters=[sim]))
        nodes.append(Node(
            package='move_drone', executable='gimbal_gazebo_node', name=f'gimbal_uav_{k}', output='log',
            parameters=[sim, {'vehicle_attitude_topic': f'/uav_{k}/fmu/out/vehicle_attitude',
                              'gimbal_status_topic': f'/uav_{k}/fmu/out/gimbal_device_attitude_status',
                              'roll_cmd_topic': gimbal[0], 'pitch_cmd_topic': gimbal[1],
                              'yaw_cmd_topic': gimbal[2]}]))
        if k not in tag_drones:
            # kamera model.sdf'te 30 Hz (inecekler tag'i siki gorsun); inmeyenlerinki render yukunu azaltmak
            # icin 15 Hz'e: gz-sensors '<kamera>/image/set_rate'. Model dogana kadar beklenir, birkac kez denenir.
            servis = f'{cam}/image/set_rate'
            nodes.append(ExecuteProcess(output='log', name=f'kamera_hizi_uav_{k}', cmd=['bash', '-c', (
                f'for i in $(seq 1 90); do gz topic -l 2>/dev/null | grep -qx "{cam}/image" && break; sleep 2; done; '
                f'for i in 1 2 3; do gz service -s {servis} --reqtype gz.msgs.Double --reptype gz.msgs.Empty '
                f'--timeout 2000 --req "data: {KAMERA_HZ_DIGER}"; sleep 2; done; '
                f'echo "uav_{k} kamerasi {KAMERA_HZ_DIGER} Hz"')]))
        if k in tag_drones:
            nodes.append(Node(
                package='apriltag_ros', executable='apriltag_node', name='apriltag', namespace=f'uav_{k}',
                output='log',
                remappings=[('image_rect', f'/uav_{k}/image_raw'), ('camera_info', f'/uav_{k}/camera_info'),
                            ('/tf', f'/uav_{k}/tf_ham')],
                parameters=[base, sim]))
    if tag_drones:                                     # pad basina buyuk/kucuk tag secimi -> /uav_<k>/tf
        nodes.append(Node(package='move_drone', executable='tag_secici.py', name='tag_secici', output='log',
                          parameters=[sim, {'drones': tag_drones}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drones', default_value='1,2,3,4,5', description='kamerasi alinacak drone numaralari'),
        DeclareLaunchArgument('tag_drones', default_value='', description='AprilTag calisacak drone numaralari'),
        DeclareLaunchArgument('tag_ids', default_value='0,1,2', description='aranacak tag ID\'leri (UGV pad\'leri)'),
        DeclareLaunchArgument('world', default_value='baylands'),
        OpaqueFunction(function=setup),
    ])
