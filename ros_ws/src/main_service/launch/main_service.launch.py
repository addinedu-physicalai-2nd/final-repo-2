"""main_service 실행 (5090). ROS_DOMAIN_ID=50 으로 켠 터미널에서:
  ros2 launch main_service main_service.launch.py
  ros2 launch main_service main_service.launch.py fake:=true     # 모듈 없이 시험 (가짜 mobile·assembly·openarm)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('main_service'), 'config', 'main_service.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('fake', default_value='false', description='가짜 모듈 3개 같이 켜기'),
        Node(package='main_service', executable='main_node', name='main_service',
             parameters=[cfg], output='screen', emulate_tty=True),
        Node(package='main_service', executable='fake_modules.py', name='fake_modules',
             output='screen', emulate_tty=True, condition=IfCondition(LaunchConfiguration('fake'))),
    ])
