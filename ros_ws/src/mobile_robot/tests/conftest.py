"""ROS·LeRobot·실제 팔 없이 도는 단위 테스트.  실행 (저장소 맨 위에서):  python3 -m pytest -q tests

ROS 와 LeRobot 모듈은 빈 껍데기로 바꿔 넣는다 (계산·상태 머신·안전 규칙만 시험).
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('mobile_robot_mission', 'mobile_robot_voice', 'mobile_robot_arm', 'mobile_robot_arm/scripts',
          'mobile_robot_common', 'mobile_robot_calibration', 'mobile_robot_tools',
          'mobile_robot_approach', 'mobile_robot_safety', 'mobile_robot_perception'):
    sys.path.insert(0, os.path.join(ROOT, p))


def _stub(name, **attrs):
    m = sys.modules.get(name) or types.ModuleType(name)
    for k, v in attrs.items():
        setattr(m, k, v)
    sys.modules[name] = m
    return m


class _Any:
    def __init__(self, *a, **k):
        pass


for n in ('rclpy', 'rclpy.node', 'rclpy.qos', 'rclpy.executors', 'std_msgs', 'std_msgs.msg', 'sensor_msgs',
          'sensor_msgs.msg', 'std_srvs',
          'std_srvs.srv', 'geometry_msgs', 'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg'):
    _stub(n)
_stub('rclpy.node', Node=_Any)
_stub('rclpy.qos', QoSProfile=_Any, DurabilityPolicy=_Any, ReliabilityPolicy=_Any, qos_profile_sensor_data=None)
_stub('sensor_msgs.msg', Image=_Any, CompressedImage=_Any)
_stub('rclpy.executors', SingleThreadedExecutor=_Any)
_stub('std_msgs.msg', String=_Any, Bool=_Any)
_stub('geometry_msgs.msg', Twist=_Any)
_stub('nav_msgs.msg', Odometry=_Any)

# LeRobot (팔): tray_teach 가 import 만 하면 되게
for n in ('lerobot', 'lerobot.robots', 'lerobot.robots.omx_follower', 'lerobot.teleoperators',
          'lerobot.teleoperators.omx_leader'):
    _stub(n)
_stub('lerobot.robots.omx_follower', OmxFollower=_Any, OmxFollowerConfig=_Any)
_stub('lerobot.teleoperators.omx_leader', OmxLeader=_Any, OmxLeaderConfig=_Any)
