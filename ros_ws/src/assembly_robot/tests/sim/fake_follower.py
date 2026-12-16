"""가짜 팔로워 (로봇 없이 arm_node·policy_node 흐름 확인용): 도메인 하나에 /joint_states + FollowJointTrajectory
궤적을 시간 비율로 재생(기본 10배 빠르게). 그리퍼는 close 명령이면 grip_stop 에서 멈춤 (부품 쥔 것처럼)
사용: ROS_DOMAIN_ID=96 python3 fake_follower.py [--speed 10] [--grip-stop 0.12]"""
import argparse
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']


class Fake(Node):
    def __init__(self, a):
        super().__init__('fake_follower')
        self.a = a
        self.q = [0.0, -1.55, 1.45, 1.45, 0.0, 0.5]
        self.lock = threading.Lock()
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.02, self.tick)
        self.create_subscription(JointTrajectory, '/leader/joint_trajectory', self.on_cmd, 10)
        ActionServer(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory", self.exec_cb,
                     cancel_callback=lambda g: CancelResponse.ACCEPT)

    def tick(self):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = JOINTS
        with self.lock:
            m.position = list(self.q)
        self.pub.publish(m)

    def set(self, pos):
        names = pos[0]
        with self.lock:
            for n, v in zip(names, pos[1]):
                k = JOINTS.index(n)
                if k == 5:
                    v = max(v, self.a.grip_stop) if v < self.q[5] else v   # 닫을 때 부품에서 멈춤
                self.q[k] = v

    def on_cmd(self, msg):
        if msg.points:
            self.set((msg.joint_names, msg.points[-1].positions))

    def exec_cb(self, gh):
        tr = gh.request.trajectory
        t0 = time.time()
        for p in tr.points:
            t = (p.time_from_start.sec + p.time_from_start.nanosec * 1e-9) / self.a.speed
            while time.time() - t0 < t:
                if gh.is_cancel_requested:
                    gh.canceled()
                    return FollowJointTrajectory.Result()
                time.sleep(0.002)
            self.set((tr.joint_names, p.positions))
        gh.succeed()
        return FollowJointTrajectory.Result()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=10.0)
    ap.add_argument('--grip-stop', type=float, default=0.12)
    a = ap.parse_args()
    rclpy.init()
    n = Fake(a)
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    ex.spin()


if __name__ == '__main__':
    main()
