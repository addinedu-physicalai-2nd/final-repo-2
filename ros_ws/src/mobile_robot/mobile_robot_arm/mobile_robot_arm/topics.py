"""팔 ros2_control 이름 한곳에 (D24 실기 뒤).

팔의 ros2_control 은 이름공간 /omx 안에서 돈다: 빅핑키 bringup 도 /robot_description·/joint_states 를 내서
같은 이름을 쓰면 컨트롤러 매니저가 빅핑키 모델(ros2_control 태그 없음)을 받고, 관절 상태도 섞임 (12-07 실기).
ros2_control 공식 문서의 '여러 컨트롤러 매니저' 방법 1 (같은 이름공간에 robot_state_publisher + controller_manager).
"""
NS = '/omx'
JOINT_STATES = f'{NS}/joint_states'
DYNAMIC_JOINT_STATES = f'{NS}/dynamic_joint_states'
ARM_FJT = f'{NS}/arm_controller/follow_joint_trajectory'
GRIPPER_FJT = f'{NS}/gripper_controller/follow_joint_trajectory'
TORQUE_SRV = f'{NS}/dynamixel_hardware_interface/set_dxl_torque'
DXL_STATE = f'{NS}/dynamixel_hardware_interface/dxl_state'
# 컨트롤러 토픽 입력 (JTC 가 받는 궤적, 로보티즈 리더→팔로워 방식): 모방학습 녹화·실행 (D30)
ARM_JT = f'{NS}/arm_controller/joint_trajectory'
GRIPPER_JT = f'{NS}/gripper_controller/joint_trajectory'
LEADER_JOINT_STATES = '/leader/joint_states'
