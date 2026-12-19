#!/usr/bin/env python3
"""저장 자세와 지금 팔 자세를 실시간 비교 — Mini 로 시작 자세를 맞출 때 '맞았다' 표시.

에피소드 녹화 전에 매번 같은 시작 자세로 맞추는 용도. 팔은 움직이지 않고 /joint_states 만 읽는다.

  python3 pose_match.py right_hang_start                 # 기본 허용 2°
  python3 pose_match.py right_hang_start --tol 1.5 --grip # 그리퍼 값도 비교

화면: 관절마다 [지금 - 목표] 차이(°)와 어느 쪽으로 움직여야 하는지(화살표).
      모든 관절이 허용 안에 0.5초 이상 있으면 'MATCH' 초록색 + 삑 소리 → 녹화 시작.
Ctrl+C 로 끝.

시작 자세 저장은 Mini 로 자세를 잡은 상태(forward)에서:
  python3 save_pose.py right_hang_start --arm right
  (forward 에서 저장하면 실측값으로 저장돼서, 이 도구가 비교하는 /joint_states 실측값과 기준이 같다)
"""
import argparse
import math
import os
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import JointState

GREEN, RED, YEL, BOLD, RST = '\033[92m', '\033[91m', '\033[93m', '\033[1m', '\033[0m'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pose', help='저장 자세 이름 (예: right_hang_start)')
    ap.add_argument('--file', default='~/openarm_poses.yaml')
    ap.add_argument('--tol', type=float, default=2.0, help='관절 허용 오차 (deg)')
    ap.add_argument('--grip', action='store_true', help='그리퍼 값도 비교')
    ap.add_argument('--grip-tol', type=float, default=0.003, help='그리퍼 허용 오차')
    ap.add_argument('--hold', type=float, default=0.5, help='이 시간 동안 계속 맞아야 MATCH (s)')
    a = ap.parse_args()

    path = os.path.expanduser(a.file)
    with open(path) as f:
        p = (yaml.safe_load(f) or {}).get(a.pose)
    if not p:
        sys.exit(f"'{a.pose}' 가 {path} 에 없음 — 먼저 save_pose.py {a.pose} --arm <팔>")
    arm = p.get('arm', 'right')
    names = p.get('joints') or [f'openarm_{arm}_joint{i}' for i in range(1, 8)] + [f'openarm_{arm}_finger_joint1']
    target = dict(zip(names, p['positions']))
    joints = [f'openarm_{arm}_joint{i}' for i in range(1, 8)]
    finger = f'openarm_{arm}_finger_joint1'

    rclpy.init()
    node = Node('pose_match')
    cur = {}

    def cb(m):
        for n, v in zip(m.name, m.position):
            cur[n] = v
    node.create_subscription(JointState, '/joint_states', cb, 10)

    ok_since, matched = None, False
    print('\033[2J', end='')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if not all(j in cur for j in joints):
                print('\033[H/joint_states 기다리는 중...', end='', flush=True)
                continue
            lines = [f'{BOLD}{a.pose}{RST} ({arm} 팔)  허용 ±{a.tol:.1f}°   Ctrl+C 끝', '']
            all_ok, worst = True, 0.0
            for i, j in enumerate(joints, 1):
                d = math.degrees(cur[j] - target[j])
                ok = abs(d) <= a.tol
                all_ok &= ok
                worst = max(worst, abs(d))
                arrow = '' if ok else ('◀ 줄이기 (-)' if d > 0 else '▶ 늘리기 (+)')
                bar = '#' * min(20, int(abs(d) / max(a.tol, 0.1) * 2))
                c = GREEN if ok else (YEL if abs(d) <= 3 * a.tol else RED)
                lines.append(f'  J{i}  {c}{d:+7.2f}°{RST}  {c}{bar:<20}{RST} {arrow}')
            if a.grip and finger in cur and finger in target:
                dg = cur[finger] - target[finger]
                okg = abs(dg) <= a.grip_tol
                all_ok &= okg
                c = GREEN if okg else RED
                lines.append(f'  grip {c}{dg:+.4f}{RST}')
            now = time.time()
            ok_since = (ok_since or now) if all_ok else None
            if ok_since and now - ok_since >= a.hold:
                lines += ['', f'{GREEN}{BOLD}  ███  MATCH — 녹화 시작해도 됨  ███{RST}']
                if not matched:
                    print('\a', end='')
                matched = True
            else:
                lines += ['', f'  최대 차이 {worst:.1f}°' + ('  (거의 맞음, 그대로 유지)' if all_ok else '')]
                matched = False
            print('\033[H' + '\n'.join(l + '\033[K' for l in lines) + '\033[J', end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
