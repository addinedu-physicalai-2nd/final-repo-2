"""로봇 없이 mission·link 흐름 시험: arm_node / policy_node 자리에 바로 성공하는 가짜 action 서버.

  ROS_DOMAIN_ID=51 python3 tests/sim/fake_skills.py --delay 0.5 [--fail cartesian]
  ROS_DOMAIN_ID=51 ros2 run openarm_robot_mission mission_node
  ROS_DOMAIN_ID=51 ros2 run openarm_robot_link link_node
  ROS_DOMAIN_ID=51 ros2 run openarm_robot_tools robot_cli load hammer
has_pose 는 --missing 에 적은 자세만 없다고 답함 (기본: left_release_exit right_standby)
"""
import argparse
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from openarm_robot_interfaces.action import ArmMove, PolicyRun

ap = argparse.ArgumentParser()
ap.add_argument('--delay', type=float, default=0.5)
ap.add_argument('--fail', default='', help='이 skill 이면 실패 (policy 도 가능)')
ap.add_argument('--missing', nargs='*', default=['left_release_exit', 'right_standby'])
a = ap.parse_args()


def arm(gh):
    g = gh.request
    r = ArmMove.Result()
    if g.skill == 'has_pose':
        r.ok = g.pose not in a.missing
    else:
        for i in range(5):
            if gh.is_cancel_requested:
                gh.canceled()
                return ArmMove.Result(ok=False, message='canceled')
            gh.publish_feedback(ArmMove.Feedback(state='running', progress=i / 5))
            time.sleep(a.delay / 5)
        r.ok = g.skill != a.fail
        r.message = 'ok' if r.ok else 'fake fail'
        print(f'arm {g.skill} {g.arm} {g.pose} {g.pose2} -> {r.ok}')
    (gh.succeed if r.ok else gh.abort)()
    return r


def policy(gh):
    print(f'policy {gh.request.tool}')
    time.sleep(a.delay * 2)
    ok = a.fail != 'policy'
    (gh.succeed if ok else gh.abort)()
    return PolicyRun.Result(ok=ok, state='done' if ok else 'failed', finger=0.008)


rclpy.init()
n = rclpy.create_node('fake_skills')
cb = ReentrantCallbackGroup()
ActionServer(n, ArmMove, '/arm_node/move', arm, callback_group=cb, cancel_callback=lambda _: CancelResponse.ACCEPT)
ActionServer(n, PolicyRun, '/policy_node/run', policy, callback_group=cb)
ex = MultiThreadedExecutor(4)
ex.add_node(n)
print('fake arm_node/move, policy_node/run 준비')
try:
    ex.spin()
except KeyboardInterrupt:
    pass
