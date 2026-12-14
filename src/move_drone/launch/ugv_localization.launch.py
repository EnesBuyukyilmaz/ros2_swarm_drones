"""
Bir UGV icin lokalizasyon (ground_vehicles.launch.py'nin namespace'li hali): odom EKF'i
(odom -> base_link), global EKF (map -> odom, <ns>/odometry/global) ve navsat_transform.
Ayarlar dual_ekf_navsat_params.yaml'dan (a200_0000 icin yazilmis anahtar <ns>'ye cevrilir).
EKF'ler pad xacro'sundaki Gazebo odometri eklentisinin yayinini kullanir; takipcilerde bu
/<ns>/odom_gz'dir ve burada <ns>/odom'a koprulenir (a200_0000'inki gz_ros_bridge.yaml'da).

Butun UGV'lerde navsat datum'u ayni (Gazebo dunyasinin orijini): her aracin 'map' frame'i
ayni dunya ENU'su, araclar ayni koordinatlarda konusur.

    ros2 launch move_drone ugv_localization.launch.py namespace:=a200_0001
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    src = os.path.join(get_package_share_directory('move_drone'), 'config', 'dual_ekf_navsat_params.yaml')
    text = open(src).read()
    assert text.count('a200_0000:') == 1, 'dual_ekf_navsat_params.yaml beklenen anahtari icermiyor'
    params = os.path.join(tempfile.gettempdir(), f'dual_ekf_navsat_{ns}.yaml')
    with open(params, 'w') as f:
        f.write(text.replace('a200_0000:', f'{ns}:'))
    tf = [('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static')]
    sim = {'use_sim_time': True}
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='odom_gz_bridge', namespace=ns,
             arguments=[f'/{ns}/odom_gz@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
             remappings=[(f'/{ns}/odom_gz', f'/{ns}/odom')], parameters=[sim], output='log'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node_map', namespace=ns,
             parameters=[params, sim], output='log',
             remappings=[('odometry/filtered', f'/{ns}/odometry/global'),
                         ('odometry/gps', f'/{ns}/odometry/gps')] + tf),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node_odom', namespace=ns,
             parameters=[params, sim], output='log',
             remappings=[('odometry/filtered', 'odometry/local')] + tf),
        Node(package='robot_localization', executable='navsat_transform_node', name='navsat_transform',
             namespace=ns, parameters=[params, sim], output='log',
             remappings=[('gps/fix', f'/{ns}/sensors/gps_0/fix'),
                         ('imu/data', f'/{ns}/sensors/imu_0/data'),
                         ('odometry/gps', f'/{ns}/odometry/gps'),
                         ('odometry/filtered', f'/{ns}/odometry/global')] + tf),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', description='UGV namespace, ornek a200_0001'),
        OpaqueFunction(function=setup),
    ])
