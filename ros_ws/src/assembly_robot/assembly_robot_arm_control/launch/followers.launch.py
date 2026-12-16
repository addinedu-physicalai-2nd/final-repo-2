"""④ 장치층: ROBOTIS omx_f_follower_ai 런치 ×2 (왼팔 도메인 96, 오른팔 97). 녹화 때는 리더 ×2 (98/99) 도 같이.

주의: 이 런치를 끄면 팔로워 토크가 꺼져서 그리퍼가 쥔 부품을 떨어뜨림.
      → 상위 노드(assembly.launch.xml)와 따로 켜 두고, 상위만 껐다 켰다 하기. 끄기 전에 그리퍼 비우기.

  ros2 launch assembly_robot_arm_control followers.launch.py
  ros2 launch assembly_robot_arm_control followers.launch.py leaders:=true   # 녹화
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def arm(name, domain, launch_file, port):
    """팔 하나 = ROBOTIS 런치를 따로 된 ros2 launch 프로세스로 (도메인 환경변수를 그 프로세스에만).
    같은 런치 안에 include 두 번 하면 ROBOTIS 런치의 이벤트 핸들러(컨트롤러 띄우기)가 범위 밖에서 돌아
    'init_position' 없음 오류 + 도메인 섞임 → 프로세스를 나눔"""
    return ExecuteProcess(
        name=name,
        cmd=['ros2', 'launch', 'open_manipulator_bringup', launch_file, ['port_name:=', port]],
        additional_env={'ROS_DOMAIN_ID': domain},
        output='screen', sigterm_timeout='10', sigkill_timeout='10')


def generate_launch_description():
    L = LaunchConfiguration
    args = [
        DeclareLaunchArgument('dom_left', default_value='96'),
        DeclareLaunchArgument('dom_right', default_value='97'),
        DeclareLaunchArgument('dom_left_leader', default_value='98'),
        DeclareLaunchArgument('dom_right_leader', default_value='99'),
        DeclareLaunchArgument('port_left', default_value='/dev/omx_left_follower'),
        DeclareLaunchArgument('port_right', default_value='/dev/omx_right_follower'),
        DeclareLaunchArgument('port_left_leader', default_value='/dev/omx_left_leader'),
        DeclareLaunchArgument('port_right_leader', default_value='/dev/omx_right_leader'),
        DeclareLaunchArgument('leaders', default_value='false', description='녹화용 리더 2대도 켜기'),
    ]
    leaders = GroupAction(condition=IfCondition(L('leaders')), actions=[
        arm('left_leader', L('dom_left_leader'), 'omx_l_leader_ai.launch.py', L('port_left_leader')),
        arm('right_leader', L('dom_right_leader'), 'omx_l_leader_ai.launch.py', L('port_right_leader')),
    ])
    return LaunchDescription(args + [
        arm('left_follower', L('dom_left'), 'omx_f_follower_ai.launch.py', L('port_left')),
        arm('right_follower', L('dom_right'), 'omx_f_follower_ai.launch.py', L('port_right')),
        leaders,
    ])
