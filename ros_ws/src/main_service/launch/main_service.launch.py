"""main_service 실행 (5090). ROS_DOMAIN_ID=50 으로 켠 터미널에서:
  ros2 launch main_service main_service.launch.py                        # main + domain_bridge (실제 모듈)
  ros2 launch main_service main_service.launch.py fake:=true             # 모듈 없이 시험 (가짜 셋, 브리지 안 켬)
  ros2 launch main_service main_service.launch.py fake_only:=mobile      # 모바일만 가짜, 조립 셀·오픈암은 진짜 (브리지에서 모바일은 뺌)
  ros2 launch main_service main_service.launch.py bridge:=false          # 브리지는 따로 켤 때
  ros2 launch main_service main_service.launch.py mobile_parked:=true    # 모바일 주차 시험 (오픈암 앞, 바퀴 안 씀, 팔만)
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('main_service')
    cfg = os.path.join(share, 'config', 'main_service.yaml')
    bridge_cfg = os.path.join(share, 'config', 'domain_bridge.yaml')
    fake = context.launch_configurations['fake'] == 'true'
    only = [m.strip() for m in context.launch_configurations['fake_only'].split(',') if m.strip()]
    bridge = context.launch_configurations['bridge'] == 'true'
    out = [Node(package='main_service', executable='main_node', name='main_service',
                parameters=[cfg, {'mobile_parked': context.launch_configurations['mobile_parked'] == 'true'}],
                output='screen', emulate_tty=True)]
    if fake or only:
        out.append(Node(package='main_service', executable='fake_modules.py', name='fake_modules',
                        parameters=[{'only': ','.join(only)}], output='screen', emulate_tty=True))
    # 가짜와 진짜가 같이 응답하지 않게: fake:=true 면 브리지 안 켬, fake_only 면 그 모듈 토픽만 브리지에서 뺌
    if bridge and not fake:
        if only:
            d = yaml.safe_load(open(bridge_cfg, encoding='utf-8'))
            d['topics'] = {t: v for t, v in d['topics'].items() if t.split('/')[1] not in only}
            f = tempfile.NamedTemporaryFile('w', suffix='_bridge.yaml', delete=False, encoding='utf-8')
            yaml.safe_dump(d, f, allow_unicode=True)
            f.close()
            bridge_cfg = f.name
        out.append(Node(package='domain_bridge', executable='domain_bridge', name='factory_bridge',
                        arguments=[bridge_cfg], output='screen', emulate_tty=True))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fake', default_value='false', description='가짜 모듈 3개 같이 켜기 (브리지 안 켬)'),
        DeclareLaunchArgument('fake_only', default_value='',
                              description='이 모듈만 가짜 (예: mobile). 나머지는 브리지로 진짜'),
        DeclareLaunchArgument('bridge', default_value='true',
                              description='domain_bridge 켜기 (50 ↔ 51·52·53, config/domain_bridge.yaml)'),
        DeclareLaunchArgument('mobile_parked', default_value='false',
                              description='모바일 주차 시험: 오픈암 앞에 세워 둠, 바퀴 안 씀 (공구는 주슬롯에 넣으면 끝)'),
        OpaqueFunction(function=_nodes),
    ])
