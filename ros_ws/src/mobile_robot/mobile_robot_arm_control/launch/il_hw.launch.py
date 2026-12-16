"""모방학습 녹화·실행용 하드웨어 (D30, 로보티즈 Physical AI Tools 방식: 리더·팔로워 둘 다 ros2_control).

  [노트북, 빈 터미널, venv 없이]  ros2 launch mobile_robot_arm_control il_hw.launch.py
    팔로워 /omx  : 힘 켬 + 컨트롤러 (켤 때 그 자리 유지, 꺼져도 힘 유지 = 우리 패치). **팔로워는 home 에서 켤 것**
    리더   /leader: 읽기만 (힘 없음) → /leader/joint_states
  robot 은 끈 상태에서 (같은 포트). 녹화 도구는 다른 터미널: il_record_ros.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('mobile_robot_arm_control')
    args = [
        DeclareLaunchArgument('follower_port', default_value='/dev/omx_follower'),
        DeclareLaunchArgument('leader_port', default_value='/dev/omx_leader'),
        DeclareLaunchArgument('mock', default_value='false'),
    ]
    leader_desc = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([pkg, 'urdf', 'leader_arm.urdf.xacro']),
        ' port_name:=', LaunchConfiguration('leader_port'),
        ' use_mock_hardware:=', LaunchConfiguration('mock'),
    ]), value_type=str)
    return LaunchDescription(args + [
        IncludeLaunchDescription(PathJoinSubstitution([pkg, 'launch', 'arm_control.launch.py']), launch_arguments={
            'port': LaunchConfiguration('follower_port'), 'mock': LaunchConfiguration('mock'),
            'torque': 'true', 'motion': 'true', 'teleop': 'true', 'output': 'log'}.items()),
        GroupAction([
            PushRosNamespace('leader'),
            Node(package='controller_manager', executable='ros2_control_node', output='log',
                 parameters=[{'robot_description': leader_desc},
                             PathJoinSubstitution([pkg, 'config', 'leader_controllers.yaml'])]),
            Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
                 parameters=[{'robot_description': leader_desc, 'frame_prefix': 'leader_'}]),
            Node(package='controller_manager', executable='spawner', output='log',
                 arguments=['joint_state_broadcaster']),
        ]),
    ])
