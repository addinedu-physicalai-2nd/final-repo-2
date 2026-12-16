"""④ 장치층: 교안 패키지로 오픈암 하드웨어를 켠다 (도메인 51).

  1) openarm_bringup  (forward_position_controller: 왼팔 ACT 용)
  2) 양팔 joint_trajectory_controller 를 inactive 로 로드 (arm_node 가 필요할 때 전환, MoveIt 이 액션에 연결)
  3) openarm_moveit moveit.launch.py (servo 없이: Cartesian·FK)
  4) (safety_filter:=true 일 때만) openarm_safety safety_filter.launch.py
     기본은 policy_node 가 정책 실행마다 새로 켬 — 컨트롤러 전환 뒤 예전 명령을 붙잡는 문제 때문

can_fd.sh · motor_check 는 이 전에 직접 (모터 16개 응답 확인).
"""
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def inc(pkg, f, args=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), 'launch', f])),
        launch_arguments=(args or {}).items())


def generate_launch_description():
    domain = LaunchConfiguration('domain')
    load = [ExecuteProcess(cmd=['ros2', 'control', 'load_controller', '--set-state', 'inactive',
                                f'{side}_joint_trajectory_controller'], output='screen')
            for side in ('left', 'right')]
    return LaunchDescription([
        DeclareLaunchArgument('domain', default_value='51'),
        DeclareLaunchArgument('moveit_delay', default_value='10.0'),
        DeclareLaunchArgument('safety_filter', default_value='false'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        inc('openarm_bringup', 'bringup.launch.py', {'robot_controller': 'forward_position_controller'}),
        TimerAction(period=6.0, actions=load),
        TimerAction(period=LaunchConfiguration('moveit_delay'), actions=[
            inc('openarm_moveit', 'moveit.launch.py'),
        ]),
        TimerAction(period=LaunchConfiguration('moveit_delay'), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [FindPackageShare('openarm_safety'), 'launch', 'safety_filter.launch.py'])),
                condition=IfCondition(LaunchConfiguration('safety_filter')))]),
    ])
