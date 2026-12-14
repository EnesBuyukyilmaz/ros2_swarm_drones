import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    home_dir = os.path.expanduser('~')

    # 1. Gazebo Simülasyonu (HATA 1 ÇÖZÜLDÜ: Dosya yolu tam ve doğru olarak belirtildi)
    gazebo_script_path = os.path.join(home_dir, 'PX4-Autopilot/Tools/simulation/gz/simulation-gazebo')
    gazebo_target_path = os.path.join(home_dir, 'PX4-Autopilot/Tools/simulation/gz')
    
    gazebo_cmd = [
        'python3', gazebo_script_path, 
        '--world', 'baylands', 
        gazebo_target_path
    ]
    
    gazebo_process = ExecuteProcess(
        cmd=gazebo_cmd,
        cwd=os.path.join(home_dir, 'PX4-Autopilot'),
        output='screen'
    )

    # 2. Clearpath Robot Spawn İşlemi (HATA 2 ÇÖZÜLDÜ: 'generate' parametresi eklendi)
    clearpath_spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare('clearpath_gz'), '/launch/robot_spawn.launch.py'
        ]),
        launch_arguments={
            'world': 'baylands',
            'generate': 'true' # Beklenen eksik parametre
        }.items()
    )

    # 3. PX4 SITL İşlemi
    px4_env = os.environ.copy()
    px4_env.update({
        'PX4_SYS_AUTOSTART': '4001',
        'PX4_SIM_MODEL': 'x500_gimbal',
        'PX4_GZ_WORLD': 'baylands',
        'PX4_GZ_STANDALONE': '1',
        'PX4_UXRCE_DDS_NS': 'uav_1'
    })
    
    px4_sitl_process = ExecuteProcess(
        cmd=['./build/px4_sitl_default/bin/px4', '-i', '1'],
        cwd=os.path.join(home_dir, 'PX4-Autopilot'),
        env=px4_env,
        output='screen'
    )

    # 4. QGroundControl İşlemi
    qgc_process = ExecuteProcess(
        cmd=['./QGroundControl-x86_64.AppImage'],
        cwd=os.path.join(home_dir, 'Downloads'),
        output='screen'
    )

    # İşlemleri sıraya koyma ve bekleme süreleri (TimerAction)
    return LaunchDescription([
        gazebo_process,
        TimerAction(
            period=5.0, # Gazebo'nun açılması için 5 saniye bekle
            actions=[clearpath_spawn]
        ),
        TimerAction(
            period=10.0, # Toplamda 10 saniye sonra PX4 başlasın
            actions=[px4_sitl_process]
        ),
        TimerAction(
            period=15.0, # Toplamda 15 saniye sonra QGC başlasın
            actions=[qgc_process]
        )
    ])