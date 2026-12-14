"""
Tüm ROS 2 tarafını tek komutta başlatır.

Önkoşul: baslat.sh çalışmış olmalı (Gazebo, Clearpath spawn, PX4 SITL,
MicroXRCEAgent, QGC). Bu dosya yalnızca ROS node'larını ayağa kaldırır.

Kullanım:
    ros2 launch move_drone sistem.launch.py
    ros2 launch move_drone sistem.launch.py use_rqt:=false use_drone:=false
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('use_rviz', default_value='true',
                          choices=['true', 'false'],
                          description='RViz2 (a200_0000 namespace) başlatılsın mı'),
    DeclareLaunchArgument('use_rqt', default_value='true',
                          choices=['true', 'false'],
                          description='rqt başlatılsın mı'),
    DeclareLaunchArgument('use_drone', default_value='true',
                          choices=['true', 'false'],
                          description='Gimbal (PX4) node komutu başlatılsın mı'),
    DeclareLaunchArgument('rviz_config', default_value='nav2_a200.rviz',
                          description='move_drone/rviz altindaki RViz yapilandirmasi (suru gorevi: gorev.rviz)'),
    DeclareLaunchArgument('drone_camera', default_value='true',
                          choices=['true', 'false'],
                          description='uav_1 kamerasi + AprilTag (/x500) koprusu; suru gorevinde false '
                                      '(her drone\'un kamerasi suru_kamera.launch.py\'de)'),
    DeclareLaunchArgument('setup_path', default_value='/home/enes/clearpath/',
                          description='Clearpath setup path'),
]


def generate_launch_description():
    pkg_move_drone = get_package_share_directory('move_drone')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    launch_dir = os.path.join(pkg_move_drone, 'launch')

    use_rviz = LaunchConfiguration('use_rviz')
    use_rqt = LaunchConfiguration('use_rqt')
    use_drone = LaunchConfiguration('use_drone')
    setup_path = LaunchConfiguration('setup_path')

    # --- 1. Gazebo <-> ROS köprüsü (clock dahil, en önce gelmeli) ---
    drone_camera = LaunchConfiguration('drone_camera')
    bridge_yaml = PythonExpression([
        "'", os.path.join(pkg_move_drone, 'config', 'gz_ros_bridge.yaml'), "' if '", drone_camera,
        "' == 'true' else '", os.path.join(pkg_move_drone, 'config', 'gz_ros_bridge_ugv.yaml'), "'"])
    gz_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'ros2_gz_bridge.launch.py')),
        launch_arguments={'drone_camera': drone_camera, 'config_file': bridge_yaml}.items(),
    )

    # --- 2. Drone tarafı ---
    gimbal_node = Node(
        package='move_drone',
        executable='gimbal_gazebo_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_drone),
    )

    # Drone TF zinciri: x500/odom -> x500/base_link -> camera_link.
    # /tf, UGV'nin TF alanına remap edilir; apriltag_node'un camera_link ->
    # landing_pad_link yayını oraya zaten relay ediliyor, böylece iki taraf
    # tek ağaçta birleşir.
    drone_tf = Node(
        package='move_drone',
        executable='drone_tf_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}],
        remappings=[
            ('/tf', '/a200_0000/tf'),
            ('/tf_static', '/a200_0000/tf_static'),
        ],
        condition=IfCondition(use_drone),
    )

    # Not: move_drone node'u kasıtlı olarak burada değil — kalkış/irtifa
    # komutunu elle vermek istediğinizde ayrı terminalden çalıştırın:
    #   ros2 run move_drone move_drone --ros-args -p z_location:=-9.0

    # --- 3. Yer aracı lokalizasyonu (dual EKF + navsat_transform) ---
    ground_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'ground_vehicles.launch.py'))
    )

    # --- 4. Nav2 (a200_0000 namespace) ---
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'ground_nav2_bringup.launch.py')),
        launch_arguments={
            'use_rviz': 'False',      # RViz'i aşağıda namespace'li açıyoruz
            'setup_path': setup_path,
        }.items(),
    )

    # --- 5. Görselleştirme ---
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'rviz_launch.py')),
        launch_arguments={
            # Baştaki slash olmadan: rviz_launch.py <robot_namespace> yerine
            # ('/', namespace) koyuyor, slash'lı verilirse //a200_0000 oluyor.
            'namespace': 'a200_0000',
            'use_namespace': 'True',
            # Global plan (<ns>/plan) ve MPPI optimal trajectory
            # (<ns>/optimal_trajectory) topic'leri hazır gelsin diye
            # nav2_default_view'ın namespace'e uyarlanmış kopyası.
            'rviz_config': PathJoinSubstitution([pkg_move_drone, 'rviz', LaunchConfiguration('rviz_config')]),
        }.items(),
        condition=IfCondition(use_rviz),
    )

    # map_server kalabalik baslangicta 'inactive'de takilabiliyor (configure cevabi lifecycle
    # yoneticisine ulasmiyor): /map yayinlanmaz. Bekci takildigini gorurse aktif eder.
    harita_bekci = Node(
        package='move_drone',
        executable='harita_bekci.py',
        name='harita_bekci',
        output='screen',
        parameters=[{'node': '/a200_0000/map_server'}],
    )

    rqt = ExecuteProcess(
        cmd=['rqt'],
        output='log',
        condition=IfCondition(use_rqt),
    )

    ld = LaunchDescription(ARGUMENTS)

    # Köprü ve /clock hemen; gerisi sim saati akmaya başladıktan sonra.
    ld.add_action(gz_bridge)
    ld.add_action(TimerAction(period=3.0, actions=[gimbal_node, drone_tf]))
    ld.add_action(TimerAction(period=5.0, actions=[ground_localization]))
    # EKF'in map->odom TF'i yayınlaması nav2'den önce olmalı, yoksa
    # costmap'ler "Checking transform" aşamasında bekler.
    ld.add_action(TimerAction(period=12.0, actions=[nav2]))
    ld.add_action(TimerAction(period=20.0, actions=[harita_bekci]))
    ld.add_action(TimerAction(period=15.0, actions=[rviz, rqt]))

    return ld
