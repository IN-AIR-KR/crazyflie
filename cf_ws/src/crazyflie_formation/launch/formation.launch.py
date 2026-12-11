"""편대 준비: Crazyswarm2 서버, 위치 추적, 편대 노드와 RViz를 띄우고 지상에서 대기한다.

    ros2 launch crazyflie_formation formation.launch.py mode:=hover          # 제자리 호버링 모드 준비
    ros2 launch crazyflie_formation formation.launch.py mode:=mission        # 스타트→골 + 봉 회피
    ros2 launch crazyflie_formation formation.launch.py start:=-0.65,0 goal:=0.65,0.1
    ros2 launch crazyflie_formation formation.launch.py backend:=sim fake_wand:=true   # 기체 없이

실기체에서는 어느 프로세스가 죽어도 나머지를 끄지 않는다. 서버가 죽으면 기체가 떨어지기 때문이다.
"""

import errno
import os
from pathlib import Path
import socket
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from crazyflie_formation import settings

SERVERS = {'cpp': 'crazyflie_server_cpp', 'cflib': 'crazyflie_server_py'}


def _arg(context, name):
    return LaunchConfiguration(name).perform(context).strip()


def start(context):
    share = Path(get_package_share_directory('crazyflie_formation')) / 'config'
    backend = _arg(context, 'backend')
    if backend not in (*SERVERS, 'sim'):
        raise ValueError('backend는 cpp / cflib / sim 중 하나입니다.')
    sim = backend == 'sim'
    config = Path(_arg(context, 'config') or share / 'formation.yaml').resolve()
    robots_file = Path(_arg(context, 'robots') or share / ('robots_sim.yaml' if sim else 'robots.yaml')).resolve()
    robots = yaml.safe_load(robots_file.read_text())
    enabled = [name for name, robot in robots['robots'].items() if robot.get('enabled')]
    if set(enabled) != {'cf1', 'cf2', 'cf3', 'cf5'}:
        raise ValueError(f'{robots_file}: cf1, cf2, cf3, cf5 네 대가 활성화되어야 합니다 (현재 {enabled}).')

    # 노드에 넘길 인자. 여기서 한 번 읽어 잘못된 설정이면 서버를 띄우기 전에 멈춘다.
    arguments = ['--config', str(config)]
    if not sim:
        arguments.append('--hardware')
    route = {}
    for key in ('mode', 'start', 'goal', 'obstacle'):
        value = _arg(context, key)
        if value:
            arguments.append(f'--{key}={value}')   # '=' 형식: 음수 좌표가 옵션으로 읽히지 않게
            if key in ('start', 'goal'):
                route[key] = settings.parse_xy(value, key)
    overrides = {'route': route} if route else {}
    if _arg(context, 'mode'):
        overrides['mode'] = _arg(context, 'mode')
    cfg = settings.load(config, overrides, hardware=not sim)
    settings.validate(cfg, len(enabled))
    if sim:
        arguments.append('--state-source=tf')
    elif not all(robots['robot_types'][robots['robots'][name]['type']]['motion_capture'].get('enabled') for name in enabled) \
            and cfg['state_source'] == 'poses':
        raise ValueError('state_source: poses인데 motion_capture가 꺼진 기체 유형이 있습니다.')

    domain = int(context.environment.get('ROS_DOMAIN_ID', '0'))
    if sys.platform.startswith('linux'):
        # An abstract Unix socket belongs to the network namespace, shared by host-network
        # containers. Holding it until launch exits also handles simultaneous starts.
        guard = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            guard.bind(f'\0crazyflie_formation.launch.{domain}')
        except OSError as exc:
            guard.close()
            if exc.errno == errno.EADDRINUSE:
                raise RuntimeError(f'ROS 도메인 {domain}에서 편대 launch가 이미 실행 중입니다.') from exc
            raise
        context.extend_globals({'crazyflie_formation_launch_guard': guard})

    actions = [LogInfo(msg=f"[formation] ROS_DOMAIN_ID={domain} | 기체 {', '.join(enabled)} | backend={backend} | mode={cfg['mode']} | "
                           f"start {cfg['route']['start']} → goal {cfg['route']['goal']}")]
    description = (Path(get_package_share_directory('crazyflie_description')) / 'urdf/crazyflie_description.urdf').read_text()
    if sim:
        bindings = _arg(context, 'firmware_bindings')
        if bindings:
            actions.append(SetEnvironmentVariable('PYTHONPATH', bindings + os.pathsep + os.environ.get('PYTHONPATH', '')))
        server = {'robot_description': description,
                  'sim': {'backend': 'np', 'controller': 'mellinger', 'max_dt': 0.0,
                          'visualizations': {'rviz': {'enabled': True, 'max_rate': 100.0}}}}
        actions.append(Node(package='crazyflie_sim', executable='crazyflie_server', name='crazyflie_server',
                            output='screen', parameters=[robots, server]))
        if _arg(context, 'fake_wand').lower() == 'true':
            wand_arguments = ['--config', str(config)]
            for key in ('start', 'goal'):
                if _arg(context, key):
                    wand_arguments.append(f'--{key}={_arg(context, key)}')
            actions.append(Node(package='crazyflie_formation', executable='fake_wand', name='fake_wand', output='screen',
                                arguments=wand_arguments, parameters=[{'use_sim_time': True}]))
    else:
        server_yaml = Path(get_package_share_directory('crazyflie')) / 'config/server.yaml'
        server = yaml.safe_load(server_yaml.read_text())['/crazyflie_server']['ros__parameters']
        server['robot_description'] = description
        if _arg(context, 'mocap').lower() != 'false':
            mocap = yaml.safe_load((share / 'motion_capture.yaml').read_text())['/motion_capture_tracking']['ros__parameters']
            if _arg(context, 'mocap_host'):
                mocap['hostname'] = _arg(context, 'mocap_host')
            # crazyswarm2 launch와 같은 방식: librigidbodytracker를 쓰는 기체만 rigid_bodies에 넣는다.
            # vendor(QTM이 6DOF 계산)는 QTM의 모든 rigid body(기체 + 봉)가 그대로 /poses에 나온다.
            mocap['rigid_bodies'] = {}
            for name in enabled:
                kind = robots['robot_types'][robots['robots'][name]['type']]['motion_capture']
                if kind.get('tracking') == 'librigidbodytracker':
                    mocap['rigid_bodies'][name] = {'initial_position': robots['robots'][name]['initial_position'],
                                                   'marker': kind['marker'], 'dynamics': kind['dynamics']}
            server['poses_qos_deadline'] = mocap['topics']['poses']['qos']['deadline']
            actions.append(LogInfo(msg=f"[formation] Qualisys {mocap['hostname']} | 봉 rigid body 이름: {cfg['obstacles']['names']}"))
            actions.append(Node(package='motion_capture_tracking', executable='motion_capture_tracking_node',
                                name='motion_capture_tracking', output='screen', parameters=[mocap]))
        actions.append(Node(package=SERVERS[backend], executable='crazyflie_server', name='crazyflie_server',
                            output='screen', parameters=[robots, server]))

    actions.append(Node(package='crazyflie_formation', executable='formation', name='formation', output='screen',
                        arguments=arguments, parameters=[{'use_sim_time': sim}]))
    if _arg(context, 'rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='formation_rviz', output='log',
                            arguments=['-d', str(share / 'formation.rviz')], parameters=[{'use_sim_time': sim}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='', description='mission / hover (비우면 formation.yaml)'),
        DeclareLaunchArgument('start', default_value='', description='스타트 x,y [m] (비우면 formation.yaml)'),
        DeclareLaunchArgument('goal', default_value='', description='골 x,y [m] (비우면 formation.yaml)'),
        DeclareLaunchArgument('obstacle', default_value='', description='true / false: 봉 회피 (비우면 formation.yaml)'),
        DeclareLaunchArgument('backend', default_value='cpp', description='cpp / cflib / sim'),
        DeclareLaunchArgument('config', default_value='', description='formation.yaml 경로'),
        DeclareLaunchArgument('robots', default_value='', description='robots.yaml 경로 (sim이면 robots_sim.yaml)'),
        DeclareLaunchArgument('mocap', default_value='true', description='false면 모캡 노드를 띄우지 않는다'),
        DeclareLaunchArgument('mocap_host', default_value='', description='QTM PC IP (비우면 motion_capture.yaml)'),
        DeclareLaunchArgument('fake_wand', default_value='false', description='sim 전용: 가짜 봉'),
        DeclareLaunchArgument('firmware_bindings', default_value='/workspace/crazyflie-firmware/build', description='sim 전용: cffirmware 경로'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=start),
    ])
