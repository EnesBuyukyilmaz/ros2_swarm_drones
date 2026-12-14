# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from nav2_common.launch import RewrittenYaml

import os

from ament_index_python.packages import get_package_share_directory

from clearpath_config.clearpath_config import ClearpathConfig
from clearpath_config.common.utils.yaml import read_yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction
)
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution
)

from launch_ros.actions import Node, PushRosNamespace, SetRemap

from nav2_common.launch import RewrittenYaml

bringup_dir = get_package_share_directory('nav2_bringup')
gps_wpf_dir = get_package_share_directory(
    "move_drone")
launch_dir = os.path.join(gps_wpf_dir, 'launch')
params_dir = os.path.join(gps_wpf_dir, "config")
nav2_params = os.path.join(params_dir, "nav2.yaml")
pkg_nav2_bringup = get_package_share_directory('move_drone')

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='true',
                          choices=['true', 'false'],
                          description='Use sim time'),
    DeclareLaunchArgument('setup_path',
                          default_value='/home/enes/clearpath/',
                          description='Clearpath setup path'),
    DeclareLaunchArgument('scan_topic',
                          default_value='',
                          description='Override the default 2D laserscan topic'),
    # scripts/generate_world_map.py ile mesh'ten uretilen yol haritasi.
    # Bos verilirse map_server baslatilmaz.
    DeclareLaunchArgument('map',
                          default_value=os.path.join(gps_wpf_dir, 'maps', 'baylands_roads.yaml'),
                          description='map_server icin harita yaml dosyasi')
]

def launch_setup(context, *args, **kwargs):
     # Launch Configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    setup_path = LaunchConfiguration('setup_path')

    # Read robot YAML
    config = read_yaml(os.path.join(setup_path.perform(context), 'robot.yaml'))
    # Parse robot YAML into config
    clearpath_config = ClearpathConfig(config)

    namespace = clearpath_config.system.namespace
    launch_nav2 = PathJoinSubstitution(
      [pkg_nav2_bringup, 'launch', 'navigation_launch.py'])
    
    # Statik yol haritasi: /<namespace>/map, frame map. Costmap'lerin
    # static_layer'i buna abone. Kendi lifecycle manager'i var cunku
    # navigation_launch.py'deki manager yalnizca navigasyon node'larini yonetir.
    map_yaml = LaunchConfiguration('map').perform(context)
    map_nodes = []
    if map_yaml:
        map_nodes = [
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[{'yaml_filename': map_yaml,
                             'frame_id': 'map',
                             'use_sim_time': use_sim_time}],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_map',
                output='screen',
                # bond_timeout: yuk altinda 4 s'lik heartbeat suresi harita sunucusunu sifirlatiyordu
                parameters=[{'bond_timeout': 20.0,
                             'autostart': True,
                             'node_names': ['map_server'],
                             'use_sim_time': use_sim_time}],
            ),
        ]

    nav2 = GroupAction([
    PushRosNamespace(namespace),
        SetRemap('/' + namespace + '/odom',
                    '/' + namespace + '/odom'),

        *map_nodes,

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_nav2),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('params_file', nav2_params),
                ('use_composition', 'False'),
                ('namespace', namespace)
                ]
        ),
    ])
    return [nav2]

def generate_launch_description():
    # Get the launch directory
    
    # configured_params = RewrittenYaml(
    #     source_file=nav2_params, root_key="", param_rewrites="", convert_types=True
    # )

    use_rviz = LaunchConfiguration('use_rviz')
    # use_mapviz = LaunchConfiguration('use_mapviz')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz',
        default_value='False',
        description='Whether to start RVIZ')

    declare_use_mapviz_cmd = DeclareLaunchArgument(
        'use_mapviz',
        default_value='False',
        description='Whether to start mapviz')

    # gazebo_cmd = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(launch_dir, 'gazebo_gps_world.launch.py'))
    # )

    # robot_localization_cmd = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(launch_dir, 'ground_vehicles.launch.py'))
    # )

    # navigation2_cmd = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(bringup_dir, "launch", "navigation_launch.py")
    #     ),
    #     launch_arguments={
    #         "use_sim_time": "True",
    #         "params_file": configured_params,
    #         "autostart": "True",
    #     }.items(),
    # )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", 'rviz_launch.py')),
        condition=IfCondition(use_rviz)
    )

    # mapviz_cmd = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(launch_dir, 'mapviz.launch.py')),
    #     condition=IfCondition(use_mapviz)
    # )

    # Create the launch description and populate
    ld = LaunchDescription(ARGUMENTS)

    # simulator launch
    # ld.add_action(gazebo_cmd)

    # robot localization launch
    ld.add_action(OpaqueFunction(function=launch_setup))
    # ld.add_action(robot_localization_cmd)

    # navigation2 launch
    # ld.add_action(navigation2_cmd)

    # viz launch
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(declare_use_mapviz_cmd)
    # ld.add_action(mapviz_cmd)
    return ld