"""OMX 팔 ros2_control (우리 것). 로보티즈 omx_f.launch.py 를 쓰지 않는 이유: 켜자마자 정해진 자세로 팔을 움직이고
(joint_trajectory_executor), 모터 EEPROM(동작 모드·한계·이동 방식)을 로보티즈 값으로 덮어씀 → docs/ENGINEERING_LOG.md D23.

  이름공간 /omx: /omx/joint_states, /omx/arm_controller/…, /omx/dynamixel_hardware_interface/… (mobile_robot_arm/topics.py)
  # 1단계: 읽기만 (힘 없음, 팔 안 움직임). robot·arm_server·tray_teach 는 꺼 둘 것 (포트 겹침)
  ros2 launch mobile_robot_arm_control arm_control.launch.py rviz:=true
  # 가짜 하드웨어 (팔 없이)
  ros2 launch mobile_robot_arm_control arm_control.launch.py mock:=true rviz:=true
  # 2단계 이후 (힘 넣기 / 움직이기): torque:=true / motion:=true  ← 팔이 home 일 때만 끌 것 (꺼지면 힘이 빠짐)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument('port', default_value='/dev/omx_follower'),
        DeclareLaunchArgument('mock', default_value='false', description='가짜 하드웨어 (팔 없이)'),
        DeclareLaunchArgument('torque', default_value='false', description='모터 힘 켜기 (기본 끔 = 읽기만)'),
        DeclareLaunchArgument('motion', default_value='false', description='arm/gripper 컨트롤러 켜기 (움직이기)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        # 이름공간: 빅핑키 bringup 의 /robot_description·/joint_states 와 섞이지 않게 (12-07 실기, mobile_robot_arm/topics.py)
        DeclareLaunchArgument('namespace', default_value='omx'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='리더로 따라하기(모방학습 녹화): 모터 속도 상한 없음 + 팔꿈치 게인 LeRobot 과 같게'),
        DeclareLaunchArgument('output', default_value='screen', description='robot 에선 own_log (화면엔 사건만)'),
    ]
    out = LaunchConfiguration('output')
    pkg = FindPackageShare('mobile_robot_arm_control')
    description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([pkg, 'urdf', 'mobile_robot_arm.urdf.xacro']),
        ' port_name:=', LaunchConfiguration('port'),
        ' use_mock_hardware:=', LaunchConfiguration('mock'),
        ' torque:=', LaunchConfiguration('torque'),
        ' teleop:=', LaunchConfiguration('teleop'),
    ]), value_type=str)
    controllers = PathJoinSubstitution([pkg, 'config', 'controllers.yaml'])

    return LaunchDescription(args + [GroupAction([
        PushRosNamespace(LaunchConfiguration('namespace')),
        Node(package='controller_manager', executable='ros2_control_node', output=out,
             parameters=[{'robot_description': description}, controllers]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output=out,
             parameters=[{'robot_description': description}]),
        Node(package='controller_manager', executable='spawner', output=out,
             arguments=['joint_state_broadcaster']),
        # 움직이는 컨트롤러는 motion:=true 일 때만. 자동으로 자세를 보내는 노드는 없음 (명령이 와야만 움직임)
        Node(package='controller_manager', executable='spawner', output=out,
             arguments=['arm_controller', 'gripper_controller'],
             condition=IfCondition(LaunchConfiguration('motion'))),
        Node(package='rviz2', executable='rviz2', output=out,
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'arm.rviz'])],   # 로보티즈 설정, 기준 좌표만 arm_mount
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])])
