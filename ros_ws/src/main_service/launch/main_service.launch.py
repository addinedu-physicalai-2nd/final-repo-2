"""main_service 실행 (5090). ROS_DOMAIN_ID=50 으로 켠 터미널에서:
  ros2 launch main_service main_service.launch.py                  # main + domain_bridge (실제 모듈)
  ros2 launch main_service main_service.launch.py fake:=true       # 모듈 없이 시험 (가짜 mobile·assembly·openarm, 브리지 안 켬)
  ros2 launch main_service main_service.launch.py bridge:=false    # 브리지는 따로 켤 때
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('main_service')
    cfg = os.path.join(share, 'config', 'main_service.yaml')
    bridge_cfg = os.path.join(share, 'config', 'domain_bridge.yaml')
    fake = LaunchConfiguration('fake')
    bridge = LaunchConfiguration('bridge')
    # 가짜 모듈과 진짜 모듈이 같이 응답하지 않게: fake:=true 면 브리지는 안 켬
    use_bridge = PythonExpression(["'", bridge, "' == 'true' and '", fake, "' != 'true'"])
    return LaunchDescription([
        DeclareLaunchArgument('fake', default_value='false', description='가짜 모듈 3개 같이 켜기'),
        DeclareLaunchArgument('bridge', default_value='true',
                              description='domain_bridge 켜기 (50 ↔ 51·52·53, config/domain_bridge.yaml)'),
        Node(package='main_service', executable='main_node', name='main_service',
             parameters=[cfg], output='screen', emulate_tty=True),
        Node(package='main_service', executable='fake_modules.py', name='fake_modules',
             output='screen', emulate_tty=True, condition=IfCondition(fake)),
        Node(package='domain_bridge', executable='domain_bridge', name='factory_bridge',
             arguments=[bridge_cfg], output='screen', emulate_tty=True, condition=IfCondition(use_bridge)),
    ])
