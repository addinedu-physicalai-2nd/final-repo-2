#!/usr/bin/env python3
"""리더로 팔로워를 움직여서 티칭 자세를 teach_*.yaml 에 저장 (기존 항목과 같은 형식, 다른 항목은 그대로 둠)

먼저 (다른 터미널, 상위 assembly.launch.xml 은 끄고)
  ros2 launch assembly_robot_arm_control followers.launch.py leaders:=true

실행 (venv 끄고)
  python3 omx_teach_leader.py --arm right --teach teach_right.yaml
입력 (Enter 로 확정)
  t        : 텔레옵 켜기 (팔로워가 지금 자세에서 --ramp 초 동안 리더 자세로 천천히 맞춤) / 다시 t 면 끄기
  1 ~ 5    : product1_grip ~ product5_grip 으로 지금 팔로워 자세 저장
  d        : deliver_drop 으로 저장 (빅핑키 트레이 위 놓는 점)
  이름     : 그 이름으로 저장 (예: product3_place)
  l        : 저장된 이름 목록,   p : 지금 손끝 위치 보기,   q : 끝내기
저장값은 팔로워 /joint_states 측정값 (리더 값 아님). 처음 저장할 때 원본을 .bak 으로 한 번 복사
"""
import argparse
import math
import os
import shutil
import sys
import threading
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_left_pickplace import fk, minjerk, ARM, GRIP   # noqa: E402

JOINTS = ARM + [GRIP]
SHORT = {'1': 'product1_grip', '2': 'product2_grip', '3': 'product3_grip', '4': 'product4_grip',
         '5': 'product5_grip', 'd': 'deliver_drop'}


def entry(q_raw, grip, offset):
    """기존 티칭 파일과 같은 항목: 관절(raw), 그리퍼, 손끝(mm), 반지름, 방위각, 피치 합, 공구 방향"""
    q = np.asarray(q_raw, float)
    p, x = fk(q + offset)
    x = x / np.linalg.norm(x)
    return {
        'joints_rad': {j: round(float(v), 5) for j, v in zip(ARM, q)},
        'gripper_rad': round(float(grip), 5),
        'tip_mm': [round(float(v) * 1000, 1) for v in p],
        'tip_radius_mm': round(math.hypot(p[0], p[1]) * 1000, 1),
        'tip_yaw_deg': round(math.degrees(math.atan2(p[1], p[0])), 1),
        'tool_pitch_sum_deg': round(math.degrees(q[1] + q[2] + q[3]), 1),
        'tool_dir': [round(float(v), 3) for v in x],
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
    }


class Teleop:
    """리더 도메인의 /leader/joint_trajectory → 팔로워 도메인의 같은 토픽으로 전달, 팔로워 /joint_states 읽기"""

    def __init__(self, a):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        self.a = a
        self.js, self.js_t = None, 0.0
        self.lead, self.lead_t = None, 0.0
        self.on = False
        self.ramp_from, self.ramp_t0 = None, 0.0
        self.lock = threading.Lock()

        self.ctx_f = rclpy.Context()
        rclpy.init(context=self.ctx_f, domain_id=a.dom_follower)
        self.nf = rclpy.create_node(f'omx_teach_leader_{a.arm}_f', context=self.ctx_f)
        self.nf.create_subscription(JointState, '/joint_states', self._on_js, 20)
        self.pub = self.nf.create_publisher(JointTrajectory, '/leader/joint_trajectory', 10)

        self.ctx_l = rclpy.Context()
        rclpy.init(context=self.ctx_l, domain_id=a.dom_leader)
        self.nl = rclpy.create_node(f'omx_teach_leader_{a.arm}_l', context=self.ctx_l)
        self.nl.create_subscription(JointTrajectory, '/leader/joint_trajectory', self._on_leader, 20)

        self.execs = []
        for ctx, node in ((self.ctx_f, self.nf), (self.ctx_l, self.nl)):
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            threading.Thread(target=ex.spin, daemon=True).start()
            self.execs.append(ex)

    def _on_js(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JOINTS):
            with self.lock:
                self.js, self.js_t = np.array([d[j] for j in JOINTS]), time.time()

    def _on_leader(self, msg):
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        if not msg.points:
            return
        d = dict(zip(msg.joint_names, msg.points[-1].positions))
        if not all(j in d for j in JOINTS):
            return
        lead = np.array([d[j] for j in JOINTS])
        with self.lock:
            self.lead, self.lead_t = lead, time.time()
            if not self.on:
                return
            u = (time.time() - self.ramp_t0) / self.a.ramp if self.a.ramp > 0 else 1.0
            cmd = lead.copy()
            if u < 1.0:                                     # 지금 팔로워 자세 → 리더 자세 천천히
                cmd = self.ramp_from + (lead - self.ramp_from) * minjerk(max(0.0, u))
            cmd[5] = max(cmd[5], self.a.g_min)              # 빈손으로 닫을 때 패드끼리 밀지 않게
        out = JointTrajectory()
        out.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in cmd]
        pt.time_from_start = msg.points[-1].time_from_start
        out.points = [pt]
        self.pub.publish(out)

    def wait(self, timeout=5.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if self.js is not None and self.lead is not None:
                    return True
            time.sleep(0.05)
        return False

    def toggle(self):
        with self.lock:
            if self.on:
                self.on = False                             # 팔로워는 마지막 명령 자세 유지 (토크 켜진 채)
                return False
            self.ramp_from, self.ramp_t0 = self.js.copy(), time.time()
            self.on = True
            return True

    def now(self):
        with self.lock:
            return None if self.js is None else (self.js.copy(), time.time() - self.js_t)

    def close(self):
        for ex in self.execs:
            ex.shutdown()
        for n, ctx in ((self.nf, self.ctx_f), (self.nl, self.ctx_l)):
            n.destroy_node()
            ctx.try_shutdown()


def load(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return yaml.safe_load(f) or {}


def save(path, data, backed):
    if not backed[0] and os.path.exists(path):
        shutil.copy(path, path + '.bak')
        backed[0] = True
        print(f'  원본 백업: {path}.bak')
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', choices=['left', 'right'], default='right')
    ap.add_argument('--teach', default=None, help='기본: teach_<arm>.yaml')
    ap.add_argument('--dom-follower', type=int, default=None, help='기본: 왼팔 96 / 오른팔 97')
    ap.add_argument('--dom-leader', type=int, default=None, help='기본: 왼팔 98 / 오른팔 99')
    ap.add_argument('--ramp', type=float, default=3.0, help='텔레옵 켤 때 리더 자세로 맞추는 시간 (초)')
    ap.add_argument('--g-min', type=float, default=0.0, help='그리퍼 명령 하한 (rad)')
    ap.add_argument('--j4-offset', type=float, default=0.0, help='모델 = 로봇 + 이 값 (손끝 계산용, 새 팔 0)')
    ap.add_argument('--max-age', type=float, default=0.3, help='이보다 오래된 /joint_states 면 저장 안 함 (초)')
    a = ap.parse_args()
    a.teach = a.teach or f'teach_{a.arm}.yaml'
    a.dom_follower = a.dom_follower if a.dom_follower is not None else (96 if a.arm == 'left' else 97)
    a.dom_leader = a.dom_leader if a.dom_leader is not None else (98 if a.arm == 'left' else 99)
    offset = np.array([0.0, 0.0, 0.0, a.j4_offset, 0.0])

    data = load(a.teach)
    print(f'{a.teach}: 항목 {len(data)}개  (팔로워 도메인 {a.dom_follower}, 리더 {a.dom_leader})')
    tel = Teleop(a)
    if not tel.wait():
        tel.close()
        sys.exit('팔로워 /joint_states 또는 리더 토픽 못 받음 (followers.launch.py leaders:=true, 도메인 확인)')
    print('준비됨. t 로 텔레옵 켜기 (리더를 팔로워 자세 근처에 두고)')

    backed = [False]
    try:
        while True:
            s = input('> ').strip()
            if not s:
                continue
            if s == 'q':
                break
            if s == 't':
                on = tel.toggle()
                print('  ▶ 텔레옵 켬' if on else '  ■ 텔레옵 끔 (팔로워는 그 자세 유지)')
                continue
            if s == 'l':
                for k in data:
                    print(f'  {k:20s} tip {data[k].get("tip_mm")}  {data[k].get("time", "")}')
                continue
            cur = tel.now()
            if cur is None:
                print('  /joint_states 없음')
                continue
            q, age = cur
            if s == 'p':
                e = entry(q[:5], q[5], offset)
                print(f'  손끝 {e["tip_mm"]} mm, 반지름 {e["tip_radius_mm"]}, 방위 {e["tip_yaw_deg"]}°, '
                      f'피치합 {e["tool_pitch_sum_deg"]}°, 그리퍼 {e["gripper_rad"]}')
                continue
            name = SHORT.get(s, s)
            if age > a.max_age:
                print(f'  /joint_states 가 {age:.1f}초 전 값 → 저장 안 함')
                continue
            e = entry(q[:5], q[5], offset)
            if name in data:
                old = data[name].get('tip_mm')
                ans = input(f'  {name} 이미 있음 (손끝 {old}) → 덮어쓸까? [y/N] ').strip().lower()
                if ans != 'y':
                    print('  취소')
                    continue
            data[name] = e
            save(a.teach, data, backed)
            print(f'  저장 {name}: 손끝 {e["tip_mm"]} mm, 피치합 {e["tool_pitch_sum_deg"]}°, 그리퍼 {e["gripper_rad"]}')
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        tel.close()
        print('끝. 팔로워는 마지막 자세 유지 (토크 켜짐). 쥔 부품이 있으면 내려놓고 followers 런치를 끄기')


if __name__ == '__main__':
    main()
