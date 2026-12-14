from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
import launch_ros.actions
import os

def generate_launch_description():
    gps_wpf_dir = get_package_share_directory("move_drone")
    rl_params_file = os.path.join(gps_wpf_dir, "config", "dual_ekf_navsat_params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("output_final_position", default_value="false"),
        DeclareLaunchArgument("output_location", default_value="~/debug.txt"),

        # LOCAL EKF YOK — Clearpath zaten /a200_0000/platform/odom/filtered yayınlıyor
        # navsat_transform ve global EKF bunu kullanacak

        # GLOBAL EKF — map -> odom TF'i yayınlar
        launch_ros.actions.Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node_map",
            namespace="a200_0000",           # ← bütün topic'ler otomatik namespace'e girer
            output="screen",
            parameters=[rl_params_file, {'use_sim_time': True}],
            remappings=[
                ("odometry/filtered", "/a200_0000/odometry/global"),
                ("odometry/gps",      "/a200_0000/odometry/gps"),
                ("/tf",               "/a200_0000/tf"),
                ("/tf_static",        "/a200_0000/tf_static"),
                
            ],
        ),
        launch_ros.actions.Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node_odom",
            namespace="a200_0000",
            output="screen",
            parameters=[rl_params_file, {"use_sim_time": True}],
            remappings=[("odometry/filtered", "odometry/local"),("/tf",               "/a200_0000/tf"),
                ("/tf_static",        "/a200_0000/tf_static")],
        ),
        
        launch_ros.actions.Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform",
            namespace="a200_0000",           # ← aynı şekilde
            output="screen",
            parameters=[rl_params_file, {"use_sim_time":True}],
            remappings=[
                ("gps/fix",           "/a200_0000/sensors/gps_0/fix"),
                ("imu/data",               "/a200_0000/sensors/imu_0/data"),
                ("odometry/gps",      "/a200_0000/odometry/gps"),
                ("/tf",               "/a200_0000/tf"),
                ("/tf_static",        "/a200_0000/tf_static"),
                ("odometry/filtered", "/a200_0000/odometry/global")
            ],
        ),
    ])


