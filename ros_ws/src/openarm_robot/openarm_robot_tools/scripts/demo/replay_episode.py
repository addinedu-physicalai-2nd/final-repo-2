#!/usr/bin/env python3
"""녹화한 LeRobot 에피소드의 action(관절 목표값)을 실제 팔에 그대로 재생.

  python replay_episode.py --root ~/.cache/huggingface/lerobot/local/hang_hammer --ep 0
  python replay_episode.py --root ... --ep 3 --speed 0.5          # 절반 속도
  python replay_episode.py --root ... --info                        # 에피소드 목록·action 이름만 보기

동작:
  1) 데이터셋에서 그 에피소드의 action 을 읽음 (영상은 안 읽어서 빠름)
  2) 지금 자세 → 에피소드 첫 자세로 천천히 이동 (--approach-vel, Enter 확인)
  3) 녹화 fps 로 action 을 forward 컨트롤러에 보냄. 그리퍼는 GripperCommand 로
  재생 중 Ctrl+C = 그 자리에서 멈춤 (forward 컨트롤러는 마지막 명령을 유지)

전제:
  - 재생할 팔이 forward 모드 (./oa_mode.sh right fwd), 다른 팔은 jtc 로 잠금 권장
  - Mini teleop · safety_filter · policy 는 꺼 둘 것 (같은 forward 토픽에 쓰면 팔이 튐)
  - 시작할 때 공구·고리 상태를 녹화 때와 같게
"""
import argparse
import glob
import json
import math
import os
import sys
import time

import numpy as np
import pandas as pd
import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

p = argparse.ArgumentParser()
p.add_argument('--root', required=True, help='데이터셋 폴더 (meta/, data/ 가 있는 곳)')
p.add_argument('--ep', type=int, default=0, help='에피소드 번호')
p.add_argument('--arm', choices=['left', 'right'], default=None, help='action 이름에 팔이 없을 때 지정')
p.add_argument('--speed', type=float, default=1.0, help='재생 속도 배율 (0.5 = 절반)')
p.add_argument('--approach-vel', type=float, default=0.3, help='첫 자세로 갈 때 최대 관절 속도 rad/s')
p.add_argument('--max-step-deg', type=float, default=8.0, help='한 프레임에 이보다 크게 바뀌면 멈춤 (튐 방지)')
p.add_argument('--no-grip', action='store_true', help='그리퍼는 재생 안 함')
p.add_argument('--yes', action='store_true', help='Enter 확인 생략')
p.add_argument('--info', action='store_true', help='에피소드 목록과 action 이름만 출력')
a = p.parse_args()

root = os.path.expanduser(a.root)
info = json.load(open(os.path.join(root, 'meta', 'info.json')))
fps = info.get('fps', 30)
names = info['features']['action'].get('names')
if isinstance(names, dict):
    names = next(iter(names.values()))
names = list(names) if names else None

files = sorted(glob.glob(os.path.join(root, 'data', '**', '*.parquet'), recursive=True))
if not files:
    sys.exit(f'{root}/data 에 parquet 없음')
df = pd.concat([pd.read_parquet(f, columns=['episode_index', 'frame_index', 'action']) for f in files])

if a.info:
    print(f'fps {fps}, action 이름 {names}')
    print(df.groupby('episode_index').size().rename('frames').to_string())
    sys.exit(0)

ep = df[df.episode_index == a.ep].sort_values('frame_index')
if ep.empty:
    sys.exit(f'에피소드 {a.ep} 없음 (있는 번호: {sorted(df.episode_index.unique())})')
acts = np.stack(ep.action.to_numpy()).astype(float)
n_dim = acts.shape[1]

# action 열 → 팔 관절 7개 + 그리퍼
arm = a.arm
if names and arm is None:
    joined = ' '.join(names).lower()
    has_l, has_r = 'left' in joined, 'right' in joined
    if has_l != has_r:
        arm = 'left' if has_l else 'right'
if arm is None:
    sys.exit(f'action 이름으로 팔을 알 수 없음: {names}  → --arm left|right 지정')


def find(i_joint):
    if names:
        for k, n in enumerate(names):
            nl = n.lower()
            if (arm in nl or 'left' not in nl and 'right' not in nl) and f'joint{i_joint}' in nl and 'finger' not in nl:
                return k
    return i_joint - 1


j_idx = [find(i) for i in range(1, 8)]
g_idx = None
if names:
    g_idx = next((k for k, n in enumerate(names) if ('finger' in n.lower() or 'grip' in n.lower())
                  and (arm in n.lower() or ('left' not in n.lower() and 'right' not in n.lower()))), None)
elif n_dim >= 8:
    g_idx = 7
print(f'에피소드 {a.ep}: {len(acts)} 프레임, {len(acts) / fps:.1f}s (fps {fps}), 팔 {arm}')
print(f'  관절 열 {j_idx}, 그리퍼 열 {g_idx}' + (f'  이름 {[names[k] for k in j_idx]}' if names else ''))
J = acts[:, j_idx]
G = acts[:, g_idx] if g_idx is not None and not a.no_grip else None

jump = np.degrees(np.max(np.abs(np.diff(J, axis=0)), axis=1)) if len(J) > 1 else np.array([0])
if jump.max() > a.max_step_deg:
    sys.exit(f'녹화 안에 한 프레임 {jump.max():.1f}° 점프가 있음 (프레임 {int(jump.argmax())}) — 확인 후 --max-step-deg 조정')


class Replayer(Node):
    def __init__(self):
        super().__init__('replay_episode')
        self.pub = self.create_publisher(Float64MultiArray, f'/{arm}_forward_position_controller/commands', 10)
        self.grip = ActionClient(self, GripperCommand, f'/{arm}_gripper_controller/gripper_cmd')
        self.q = {}
        self.create_subscription(JointState, '/joint_states', self.cb, 10)

    def cb(self, m):
        for n, v in zip(m.name, m.position):
            self.q[n] = v

    def cur(self):
        return np.array([self.q[f'openarm_{arm}_joint{i}'] for i in range(1, 8)])

    def send(self, q):
        self.pub.publish(Float64MultiArray(data=[float(v) for v in q]))

    def send_grip(self, v):
        g = GripperCommand.Goal()
        g.command.position = float(v)
        g.command.max_effort = 10.0
        self.grip.send_goal_async(g)


rclpy.init()
n = Replayer()
t0 = time.time()
while not all(f'openarm_{arm}_joint{i}' in n.q for i in range(1, 8)):
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() - t0 > 5:
        sys.exit('/joint_states 를 못 받음 (bringup, ROS_DOMAIN_ID 확인)')
if n.pub.get_subscription_count() == 0:
    sys.exit(f'/{arm}_forward_position_controller/commands 를 받는 쪽이 없음 → ./oa_mode.sh {arm} fwd')

q0 = n.cur()
d0 = np.degrees(np.abs(J[0] - q0))
print('  첫 자세까지 차이[deg]: ' + ' '.join(f'J{i + 1}={v:.1f}' for i, v in enumerate(d0)))
if not a.yes:
    input('  Enter = 첫 자세로 천천히 이동 (Ctrl+C = 취소) ')

try:
    # 1) 첫 자세로 보간
    T = max(1.0, float(np.max(np.abs(J[0] - q0))) / a.approach_vel)
    steps = int(T * 50)
    for k in range(1, steps + 1):
        s = k / steps
        s = s * s * (3 - 2 * s)
        n.send(q0 + (J[0] - q0) * s)
        rclpy.spin_once(n, timeout_sec=0.0)
        time.sleep(T / steps)
    if G is not None:
        n.send_grip(G[0])
    time.sleep(0.5)
    if not a.yes:
        input(f'  Enter = 재생 시작 ({len(J) / fps / a.speed:.1f}s, 속도 x{a.speed})  Ctrl+C = 멈춤 ')

    # 2) 재생
    dt = 1.0 / (fps * a.speed)
    last_g = None
    t_start = time.time()
    for k in range(len(J)):
        n.send(J[k])
        if G is not None and (last_g is None or abs(G[k] - last_g) > 0.002):
            n.send_grip(G[k])
            last_g = G[k]
        rclpy.spin_once(n, timeout_sec=0.0)
        if k % int(max(1, fps)) == 0:
            print(f'\r  {k}/{len(J)} 프레임', end='', flush=True)
        wait = t_start + (k + 1) * dt - time.time()
        if wait > 0:
            time.sleep(wait)
    print(f'\r  재생 끝 ({len(J)} 프레임). 팔은 마지막 자세 유지')
except KeyboardInterrupt:
    print('\n  멈춤 — 팔은 마지막 명령 자세 유지')
finally:
    n.destroy_node()
    rclpy.try_shutdown()
