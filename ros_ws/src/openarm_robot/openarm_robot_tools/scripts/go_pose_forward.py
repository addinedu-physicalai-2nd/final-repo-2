#!/usr/bin/env python3
"""forward 모드(ACT 추론 중)에서 저장된 자세로 한 팔을 천천히 보내는 노드.

  python3 go_pose_forward.py --pose right_standby
  python3 go_pose_forward.py --pose right_standby --topic /right_forward_position_controller/commands
  python3 go_pose_forward.py --pose left_start --grip-only   # 팔은 그대로, 그리퍼만 left_start 값(열림)으로

- ~/openarm_poses.yaml 의 자세(save_pose.py로 저장한 것)를 읽음
- /joint_states 현재값 -> 목표값까지 선형 보간, 최대 속도 --vel rad/s
- 목표 도달 후 종료 (forward 컨트롤러는 마지막 명령을 유지)
"""
import argparse, os, sys, time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pose', default='right_standby')
    ap.add_argument('--file', default=os.path.expanduser('~/openarm_poses.yaml'))
    ap.add_argument('--topic', default=None, help='기본: /{arm}_forward_position_controller/commands')
    ap.add_argument('--vel', type=float, default=0.3, help='최대 관절 속도 rad/s')
    ap.add_argument('--n', type=int, default=7, help='명령 길이(컨트롤러 관절 수, 그리퍼 포함이면 8)')
    ap.add_argument('--yes', action='store_true')
    ap.add_argument('--grip-only', action='store_true',
                    help='팔은 지금 자세 그대로, 그리퍼만 --pose 의 그리퍼 값(또는 --grip)으로 (자동으로 --n 8)')
    ap.add_argument('--grip', type=float, default=None, help='그리퍼 목표값 직접 지정')
    a = ap.parse_args()
    if a.grip_only or a.grip is not None:
        a.n = 8

    poses = yaml.safe_load(open(a.file))
    if a.pose not in poses:
        sys.exit(f'[ERR] {a.pose} 없음. 저장된 자세: {list(poses)}')
    p = poses[a.pose]
    arm = p['arm']
    goal = np.array(p['positions'][:a.n], dtype=float)
    topic = a.topic or f'/{arm}_forward_position_controller/commands'

    rclpy.init()
    node = Node('go_pose_forward')
    pub = node.create_publisher(Float64MultiArray, topic, 10)
    state = {}

    def cb(msg):
        for n, q in zip(msg.name, msg.position):
            state[n] = q
    node.create_subscription(JointState, '/joint_states', cb, 10)

    # 현재 자세 읽기 (이름에 arm 과 jointK 가 들어간 관절)
    def names():
        out = []
        for k in range(1, 8):
            m = [n for n in state if arm in n and n.endswith(f'joint{k}') and 'finger' not in n]
            out.append(m[0] if m else None)
        if a.n == 8:
            m = [n for n in state if arm in n and 'finger_joint1' in n]
            out.append(m[0] if m else None)
        return out

    t0 = time.time()
    while rclpy.ok() and (None in names()) and time.time() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
    jn = names()
    if None in jn:
        sys.exit(f'[ERR] /joint_states 에서 {arm} 관절을 못 찾음: {list(state)}')
    if pub.get_subscription_count() == 0:
        print(f'[WARN] {topic} 구독자 없음 -> forward 모드 bringup인지, 토픽 이름 확인: '
              f'ros2 topic list | grep forward')
        sys.exit(1)

    cur = np.array([state[n] for n in jn])
    if a.grip is not None:
        goal[7] = a.grip
    if a.grip_only:
        goal[:7] = cur[:7]          # 팔은 그대로
    diff = goal - cur
    T = max(np.max(np.abs(diff)) / a.vel, 0.5)
    print(f'[{arm}] {a.pose}  최대 변화 {np.degrees(np.max(np.abs(diff))):.1f}° -> {T:.1f}s 동안 이동')
    for n, c, g in zip(jn, cur, goal):
        print(f'  {n:28s} {c:+.3f} -> {g:+.3f}')
    if not a.yes:
        input('Enter = 실행 / Ctrl+C = 취소 ')

    rate = 0.02  # 50Hz
    steps = int(T / rate)
    for i in range(1, steps + 1):
        s = i / steps
        s = 3 * s**2 - 2 * s**3          # 부드러운 가감속
        pub.publish(Float64MultiArray(data=(cur + diff * s).tolist()))
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(rate)
    for _ in range(10):
        pub.publish(Float64MultiArray(data=goal.tolist()))
        time.sleep(rate)
    rclpy.spin_once(node, timeout_sec=0.2)
    err = np.degrees(np.abs(goal - np.array([state[n] for n in jn])))
    print(f'완료. 오차 최대 {err.max():.2f}°')
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
