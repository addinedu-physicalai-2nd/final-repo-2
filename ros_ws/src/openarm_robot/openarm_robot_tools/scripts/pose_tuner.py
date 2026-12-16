#!/usr/bin/env python3
"""저장한 자세를 관절값 숫자로 미세 조정하는 도구 (MoveIt joint goal, 교안 MoveGroupHelper 사용).

키보드 Servo 는 손끝을 축 방향으로 밀기 때문에 손목 각도를 1~2° 단위로 맞추기 어렵다.
여기서는 관절 하나를 원하는 만큼 바꾸고 그 자세로 이동한 뒤, 손끝 방향(roll/pitch/yaw)을 숫자로 확인한다.

실행 (bringup 옵션 없음 + moveit.launch.py 가 떠 있어야 함):
  python3 pose_tuner.py --arm right --pose right_receive
명령 (입력 후 Enter):
  6 +2        J6 를 +2° 바꾸고 이동        (각도 단위: deg)
  7 -0.5      J7 를 -0.5° 바꾸고 이동
  p           현재 관절값 · 손끝 위치 · roll/pitch/yaw · 각 축의 수직선 대비 각도(기울기) 출력
  s <이름>    지금 목표 자세를 저장 (이름 생략 시 불러온 이름에 덮어쓰기)
  l <이름>    저장 자세를 불러와 이동
  h           home(bringup 영점 자세)으로 이동
  q           끝내기
"""
import argparse
import math
import os

import rclpy
import tf2_ros
import yaml


def euler_from_quaternion(x, y, z, w):
    """쿼터니언 -> roll, pitch, yaw [rad] (ZYX, tf_transformations 와 같은 결과)."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw
from rclpy.node import Node

from openarm_moveit.robot import BASE_FRAME, Arm
from openarm_moveit.utils import MoveGroupHelper, spin_sleep

MAX_STEP_DEG = 10.0      # 한 번에 바꿀 수 있는 최대 각도 (실수로 큰 값 입력 방지)


def load_poses(path):
    if os.path.exists(path):
        with open(path) as f:
            return yaml.safe_load(f) or {}
    return {}


class PoseTuner(Node):

    def __init__(self, side, path):
        super().__init__('pose_tuner')
        self.arm = Arm(side)
        self.path = path
        self.helper = MoveGroupHelper(self, self.arm)
        self.helper.max_velocity_scaling = min(self.helper.max_velocity_scaling, 0.1)   # 천천히
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, None, spin_thread=True)
        self.joints = [f'openarm_{side}_joint{i}' for i in range(1, 8)]
        self.finger = f'openarm_{side}_finger_joint1'
        self.target = None          # {관절: 값}
        self.name = None

    # --- 상태 -----------------------------------------------------------------
    def current_joints(self):
        spin_sleep(self, 0.2)       # 입력을 기다리는 동안 쌓인 joint_states 를 받아 최신 값으로
        js = self.helper.current_robot_state().joint_state
        d = dict(zip(js.name, js.position))
        return {j: d[j] for j in self.joints if j in d}, d.get(self.finger, 0.0)

    def print_state(self):
        cur, grip = self.current_joints()
        print('  관절[deg]: ' + '  '.join(f'J{i+1}={math.degrees(cur[j]):+7.2f}'
                                        for i, j in enumerate(self.joints) if j in cur))
        try:
            t = self.tf_buffer.lookup_transform(BASE_FRAME, self.arm.tcp_link, rclpy.time.Time())
            p, q = t.transform.translation, t.transform.rotation
            r, pi, y = euler_from_quaternion(q.x, q.y, q.z, q.w)
            print(f'  손끝 위치[m]: x={p.x:+.3f} y={p.y:+.3f} z={p.z:+.3f}')
            print(f'  손끝 방향[deg]: roll={math.degrees(r):+7.2f} pitch={math.degrees(pi):+7.2f} '
                  f'yaw={math.degrees(y):+7.2f}   (기준 {BASE_FRAME})')
            # 손끝 각 축이 수직선(베이스 z)과 이루는 각: 서빙판 법선 축이 0° 또는 180° 면 수평
            zx = 2 * (q.x * q.z - q.w * q.y)
            zy = 2 * (q.y * q.z + q.w * q.x)
            zz = 1 - 2 * (q.x * q.x + q.y * q.y)
            ang = {k: math.degrees(math.acos(max(-1.0, min(1.0, v)))) for k, v in (('x', zx), ('y', zy), ('z', zz))}
            tilt = {k: min(a, 180 - a) for k, a in ang.items()}
            k = min(tilt, key=tilt.get)
            print('  수직선과의 각[deg]: ' + '  '.join(f'{a}축={ang[a]:6.1f}' for a in 'xyz')
                  + f'   -> 가장 수직인 {k}축 기준 기울기 {tilt[k]:.1f}°')
        except tf2_ros.TransformException as e:
            print(f'  TF 를 읽지 못했습니다 — {e}')

    # --- 이동 -----------------------------------------------------------------
    def move(self, goal):
        if self.helper.go_to_joint_goal(goal):
            self.target = dict(goal)
            spin_sleep(self, 0.3)
            self.print_state()
            return True
        print('  이동 실패 — 목표를 되돌립니다')
        return False

    def load(self, name):
        pose = load_poses(self.path).get(name)
        if pose is None:
            print(f"  '{name}' 이 {self.path} 에 없습니다")
            return
        if pose.get('arm') != self.arm.side:
            print(f"  '{name}' 은 {pose.get('arm')} 팔 자세입니다 (지금 {self.arm.side})")
            return
        goal = {j: v for j, v in zip(pose['joints'], pose['positions']) if j in self.joints}
        print(f"  '{name}' 으로 이동")
        if self.move(goal):
            self.name = name

    def nudge(self, idx, deg):
        if not 1 <= idx <= 7:
            print('  관절 번호는 1~7')
            return
        if abs(deg) > MAX_STEP_DEG:
            print(f'  한 번에 {MAX_STEP_DEG}° 까지만 바꿀 수 있습니다')
            return
        if self.target is None:
            self.target, _ = self.current_joints()
        goal = dict(self.target)
        goal[self.joints[idx - 1]] += math.radians(deg)
        print(f'  J{idx} {deg:+.2f}° 이동')
        self.move(goal)

    def save(self, name):
        name = name or self.name
        if not name:
            print('  저장할 이름을 주세요: s <이름>')
            return
        if self.target is None:
            self.target, _ = self.current_joints()
        _, grip = self.current_joints()
        poses = load_poses(self.path)
        poses[name] = {'arm': self.arm.side, 'joints': self.joints + [self.finger],
                       'positions': [round(float(self.target[j]), 4) for j in self.joints] + [round(float(grip), 4)]}
        with open(self.path, 'w') as f:
            yaml.safe_dump(poses, f, sort_keys=False, allow_unicode=True)
        self.name = name
        print(f"  '{name}' 저장 → {self.path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', default='right', choices=['right', 'left'])
    ap.add_argument('--pose', default='', help='시작할 저장 자세 이름')
    ap.add_argument('--file', default='~/openarm_poses.yaml')
    args = ap.parse_args()

    rclpy.init()
    node = PoseTuner(args.arm, os.path.expanduser(args.file))
    h = node.helper
    if not (h.wait_for_servers(timeout_sec=30.0) and h.wait_for_joint_state(timeout_sec=10.0)):
        raise SystemExit('move_group 이나 joint_states 가 없습니다 (bringup 옵션 없이 + moveit.launch.py)')
    if args.pose:
        node.load(args.pose)
    else:
        node.print_state()
    print(__doc__.split('명령 (입력 후 Enter):')[1])
    try:
        while rclpy.ok():
            line = input(f"[{node.name or '-'}] > ").strip()
            if not line:
                continue
            cmd, *rest = line.split()
            if cmd == 'q':
                break
            elif cmd == 'p':
                node.print_state()
            elif cmd == 's':
                node.save(rest[0] if rest else None)
            elif cmd == 'l' and rest:
                node.load(rest[0])
            elif cmd == 'h':
                h.go_to_named('home')
                node.target = None
            elif cmd.isdigit() and rest:
                try:
                    node.nudge(int(cmd), float(rest[0]))
                except ValueError:
                    print('  예: 6 +2  (J6 를 +2°)')
            else:
                print('  알 수 없는 명령')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
