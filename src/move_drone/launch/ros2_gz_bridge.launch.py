from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, TextSubstitution
from ros_gz_bridge.actions import RosGzBridge
from ament_index_python.packages import get_package_share_directory
import os
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import ComposableNodeContainer


def generate_launch_description():
    # 1. Paketin yüklendiği klasörü bul (install içindeki share)
    pkg_share = get_package_share_directory('move_drone')
    apriltag_config_file = os.path.join(pkg_share,'config','tags.yaml')
    # 2. Varsayılan YAML yolunu oluştur
    default_config_path = os.path.join(pkg_share, 'config', 'gz_ros_bridge.yaml')

    # 3. Argümanları tanımla (default_value ekleyerek)
    declare_bridge_name_cmd = DeclareLaunchArgument(
        'bridge_name', 
        default_value='gz_ros_bridge',
        description='Name of ros_gz_bridge node'
    )

    # false: uav_1 kamerasi + AprilTag (x500 container'i) acilmaz (suru gorevi: suru_kamera.launch.py)
    declare_drone_camera_cmd = DeclareLaunchArgument('drone_camera', default_value='true')

    declare_config_file_cmd = DeclareLaunchArgument(
        'config_file', 
        default_value=default_config_path, # Hiçbir şey yazmazsan buraya bakar
        description='Full path to the YAML config file'
    )

    composable_nodes = [
        ComposableNode(
            package='image_proc',
            plugin='image_proc::RectifyNode',
            name='rectify_node',
            namespace='x500',
            remappings=[
                ('image', 'image_raw'),
                ('image_rect', 'image_rect')
            ],
        ),
            # Create the AprilTag node
    ComposableNode(
        package='apriltag_ros',
        plugin='AprilTagNode',
        name='apriltag_node',
        namespace='x500',
        remappings=[
            ('image_rect', 'image_raw'),
            ('camera_info', 'camera_info'),
        ],
        extra_arguments=[
            {'use_intra_process_comms': True},
            {'__ns': '/x500'}   # namespace altında çalışır
        ],
        parameters=[
            apriltag_config_file,
            {'use_sim_time': True}
        ],
    )
    
            # ComposableNode(
        #     package='image_proc',
        #     plugin='image_proc::CropDecimateNode',
        #     name='crop_decimate_node',
        #     remappings=[
        #         ('in/image_raw', '/x500/image_raw'),
        #         ('out/image_raw', '/x500/image_downsized')
        #     ],
        #     parameters={
        #         'decimation_x': 2,
        #         'decimation_y': 2,
        #     }
        # )
    ]

    container = ComposableNodeContainer(
        name='image_proc_container',
        namespace='',                          # '' is fine; '/' also works
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=composable_nodes,
        condition=IfCondition(LaunchConfiguration('drone_camera')),
    )
    relayNode = Node(
        package='topic_tools',
        executable='relay',
        name='apriltag_tf_relay',
        namespace='x500',
        arguments=['/tf', '/a200_0000/tf'],
        parameters=[{'use_sim_time': True}]
    )
    bridge_node = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    name='gz_ros_bridge', # Çıktıda görünen tam düğüm adın bu olmalı
    parameters=[{
        'config_file': LaunchConfiguration('config_file'), # YAML dosyanın yolu
        'use_sim_time': True,
        # Düğüm adın ve topic adınla birebir eşleşen QoS override parametresi:
        # 'qos_overrides./x500/camera_info.publisher.reliability': 'best_effort',
        # 'qos_overrides./x500/image_raw.publisher.reliability': 'best_effort'
    }],
    output='screen'
    )
    # image_bridge = Node(
    #     package='ros_gz_image',
    #     executable='image_bridge',
    #     arguments=['/world/baylands/model/x500_gimbal_0/link/camera_link/sensor/camera/image'],
    #     output='screen',
    #     remappings=[
    #         ('/world/baylands/model/x500_gimbal_0/link/camera_link/sensor/camera/image', '/x500/image_raw')
    #     ],
    #     # EKLENEN KISIM: Orijinal topic ismi üzerinden QoS profilini Best Effort'a zorluyoruz
    #     parameters=[{
    #         'qos_overrides./world/baylands/model/x500_gimbal_0/link/camera_link/sensor/camera/image.publisher.reliability': 'best_effort'
    #     }]
    # )

    ld  = LaunchDescription()
    ld.add_action(declare_bridge_name_cmd)
    ld.add_action(declare_config_file_cmd)
    ld.add_action(declare_drone_camera_cmd)
    ld.add_action(bridge_node)
    ld.add_action(container)
    # ld.add_action(relayNode)
    # ld.add_action(image_bridge)
    return ld

# enes@enes-computer:~/ros2_swarm_drones_ws$ ros2 run ros_gz_bridge parameter_bridge   /model/x500_gimbal_0/command/gimbal_roll@std_msgs/msg/Float64@gz.msgs.Double   /model/x500_gimbal_0/command/gimbal_pitch@std_msgs/msg/Float64@gz.msgs.Double   /model/x500_gimbal_0/command/gimbal_yaw@std_msgs/msg/Float64@gz.msgs.Double
