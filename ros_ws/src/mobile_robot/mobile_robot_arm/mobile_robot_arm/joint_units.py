"""LeRobot 단위 ↔ ros2_control(로보티즈 드라이버) 라디안. ROS 없음 (테스트 가능).

LeRobot (우리 캘리브레이션 파일: 오프셋 0, 범위 0~4095)
  팔 관절: u = raw / 4095 × 200 − 100   (−100~100, 1 ≈ 1.8°)
  그리퍼 : u = raw / 4095 × 100         (0~100)
로보티즈 dynamixel_hardware_interface (xl430_w250.model / xl330_m288.model)
  rad = raw × 0.0015339807878856412 − π   (raw 2048 = 0 rad)
"""
import math

K = 0.0015339807878856412            # rad / raw
TICKS_MAX = 4095
# 우리 이름 → 로보티즈 관절 이름 (omx_f URDF)
JOINTS = {'shoulder_pan': 'joint1', 'shoulder_lift': 'joint2', 'elbow_flex': 'joint3',
          'wrist_flex': 'joint4', 'wrist_roll': 'joint5', 'gripper': 'gripper_joint_1'}


def raw_to_rad(raw):
    return raw * K - math.pi


def rad_to_raw(rad):
    return (rad + math.pi) / K


def lerobot_to_rad(name, u):
    raw = u / 100 * TICKS_MAX if name == 'gripper' else (u + 100) / 200 * TICKS_MAX
    return raw_to_rad(raw)


def rad_to_lerobot(name, rad):
    raw = rad_to_raw(rad)
    return raw / TICKS_MAX * 100 if name == 'gripper' else raw / TICKS_MAX * 200 - 100


def pose_to_rad(q):
    """{우리 관절 이름: LeRobot 값} → {로보티즈 관절 이름: rad}."""
    return {JOINTS[m]: lerobot_to_rad(m, v) for m, v in q.items() if m in JOINTS}
