"""
Suru formasyonu: her drone icin bir formation_agent.

Onkosul: ./baslat.sh suru (Gazebo + uav_1 PX4 + MicroXRCEAgent + suru_px4.sh ile uav_2..uav_N).
/clock koprusunu bu dosya acar; sistem.launch.py de calisiyorsa clock_bridge:=false verin.
uav_1'e komut veren drone_mission bu sirada CALISMAMALI.

Kullanim:
    ros2 launch move_drone formation.launch.py
    ros2 launch move_drone formation.launch.py n:=3 graph:=line shape:=V altitude:=30

Komutlar (hepsine birden):
    ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: takeoff}"
    ... formation | go | shape line | hold | land

Iletisim grafi MATLAB'daki formation.buildGraph ile aynidir: her takipci
formasyon icin yalnizca lidere bir adim daha yakin komsularini dinler
('parents'); carpisma onleme icin herkesin mesajini dinler ('peers').
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('n', default_value='5', description='Drone sayisi (uav_1..uav_n)'),
    DeclareLaunchArgument('leader', default_value='1', description='Lider drone numarasi'),
    DeclareLaunchArgument('graph', default_value='wing', choices=['wing', 'line', 'ring', 'complete'],
                          description='Iletisim grafi (wing: V kanatlari, her drone onundekini dinler)'),
    DeclareLaunchArgument('shape', default_value='V', description='Baslangic sekli: V | line | column | circle'),
    DeclareLaunchArgument('altitude', default_value='30.0', description='Ucus irtifasi [m] (dunya ENU z)'),
    DeclareLaunchArgument('spacing', default_value='5.0', description='Komsu slotlar arasi mesafe [m]'),
    DeclareLaunchArgument('leader_speed', default_value='2.0', description='Liderin rota hizi [m/s]'),
    DeclareLaunchArgument('route', default_value='0,0,-18,36,42,36,42,-4,0,0',
                          description='Liderin rotasi x1,y1,x2,y2,... [m], liderin go anindaki konumuna gore (ENU)'),
    DeclareLaunchArgument('corner_radius', default_value='12.0', description='Rota koselerinin yaricapi [m]'),
    DeclareLaunchArgument('approach_speed', default_value='4.0',
                          description="'ugv' komutunda liderin UGV'ye yaklasma hizi [m/s] (takipcilere pay kalsin: <= 4)"),
    DeclareLaunchArgument('observe_height', default_value='15.0',
                          description="Liderin UGV'nin ustundeki gozlem irtifasi [m] (drone_mission hover_height ile ayni)"),
    DeclareLaunchArgument('observe_offset_right', default_value='5.0',
                          description="Gozlem noktasi UGV'nin bu kadar saginda [m] (drone_mission hover_offset_right)"),
    DeclareLaunchArgument('descend_distance', default_value='40.0',
                          description='Lider gozlem noktasina bu yatay mesafeden itibaren alcalir [m]'),
    DeclareLaunchArgument('descent_rate', default_value='1.0',
                          description='Liderin alcalma hizi [m/s]'),
    DeclareLaunchArgument('v_max', default_value='5.0',
                          description="Drone'larin yatay hiz komutu siniri [m/s] (yaklasma hizindan ~4 m/s fazla olmali)"),
    DeclareLaunchArgument('clock_bridge', default_value='true', choices=['true', 'false'],
                          description='Gazebo /clock koprusu (sistem.launch.py aciksa false)'),
]


def build_graph(n, kind, leader):
    """formation.buildGraph: komsuluk, lidere adim sayisi, dinlenen komsular."""
    adj = {i: set() for i in range(1, n + 1)}
    if kind == 'wing':
        # V kanatlari: takipciler numara sirasiyla slot 2..n'e oturur (formation_agent ile ayni);
        # slot 2 ve 3 liderin yaninda, slot k (k >= 4) ayni kanatta onundeki slot k-2'nin arkasinda
        order = [leader] + [i for i in range(1, n + 1) if i != leader]     # order[s-1] = slot s'teki drone
        for s in range(2, n + 1):
            j = order[0] if s <= 3 else order[s - 3]
            adj[order[s - 1]].add(j)
            adj[j].add(order[s - 1])
    elif kind == 'line':
        for i in range(1, n):
            adj[i].add(i + 1)
            adj[i + 1].add(i)
    elif kind == 'ring':
        for i in range(1, n + 1):
            j = i % n + 1
            adj[i].add(j)
            adj[j].add(i)
    else:
        for i in adj:
            adj[i] = set(range(1, n + 1)) - {i}
    hops = {leader: 0}
    frontier = [leader]
    while frontier:
        nxt = []
        for i in frontier:
            for j in sorted(adj[i]):
                if j not in hops:
                    hops[j] = hops[i] + 1
                    nxt.append(j)
        frontier = nxt
    parents = {i: sorted(j for j in adj[i] if j in hops and hops.get(i, -1) - 1 == hops[j])
               for i in adj if i != leader}
    return hops, parents


def launch_agents(context):
    n = int(LaunchConfiguration('n').perform(context))
    leader = int(LaunchConfiguration('leader').perform(context))
    kind = LaunchConfiguration('graph').perform(context)
    route = [float(v) for v in LaunchConfiguration('route').perform(context).split(',')]
    if len(route) < 4 or len(route) % 2:
        raise RuntimeError('route: en az iki nokta, x,y ciftleri halinde olmali')

    hops, parents = build_graph(n, kind, leader)
    missing = [i for i in range(1, n + 1) if i not in hops]
    if missing:
        raise RuntimeError(f'graf bagli degil: {missing} lidere ulasamiyor')

    common = {
        'leader_id': leader,
        'n_drones': n,
        'shape': LaunchConfiguration('shape').perform(context),
        'altitude': float(LaunchConfiguration('altitude').perform(context)),
        'spacing': float(LaunchConfiguration('spacing').perform(context)),
        'leader_speed': float(LaunchConfiguration('leader_speed').perform(context)),
        'route': route,
        'corner_radius': float(LaunchConfiguration('corner_radius').perform(context)),
        'approach_speed': float(LaunchConfiguration('approach_speed').perform(context)),
        'observe_height': float(LaunchConfiguration('observe_height').perform(context)),
        'observe_offset_right': float(LaunchConfiguration('observe_offset_right').perform(context)),
        'descend_distance': float(LaunchConfiguration('descend_distance').perform(context)),
        'descent_rate': float(LaunchConfiguration('descent_rate').perform(context)),
        'v_max': float(LaunchConfiguration('v_max').perform(context)),
        'graph': kind,
    }
    actions = []
    for i in range(1, n + 1):
        par = parents.get(i, [])
        info = 'LIDER' if i == leader else f'lidere {hops[i]} adim, dinledigi {par}'
        actions.append(LogInfo(msg=f'uav_{i}: {info}'))
        actions.append(Node(
            package='move_drone',
            executable='formation_agent',
            name=f'formation_agent_{i}',
            output='screen',
            parameters=[dict(common, **{
                'id': i,
                'parents': par if par else [0],      # bos liste tip veremiyor; 0 = yok
                'peers': [j for j in range(1, n + 1) if j != i],
                'px4_namespace': f'/uav_{i}',
                'target_system': i,
                # mesafe sensorleri (suru_kamera.launch.py kopruler): alcalirken engelde durmak icin
                'range_topics': [f'/uav_{i}/mesafe/{y}' for y in ('asagi', 'ileri', 'yatay', 'yukari')],
            })],
        ))
    return actions


def generate_launch_description():
    clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='swarm_clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='log',
        condition=IfCondition(LaunchConfiguration('clock_bridge')),
    )
    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(clock)
    ld.add_action(OpaqueFunction(function=launch_agents))
    return ld
