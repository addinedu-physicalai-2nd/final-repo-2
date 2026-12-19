#!/usr/bin/env python3
"""오른팔 트레이 잡기 데모: (접근점) → (수평 직선) → right_grap → 그리퍼 닫기 → 닫은 채 같은 높이로 빼기.

접근점(기본): 잡은 자세 right_grap 하나만 있으면 된다. 같은 높이·같은 손끝 방향으로 --back-cm(기본 5 cm)
  뒤로 뺀 점을 계산하고 IK 로 그 관절값을 구한다. '뒤' = 손끝 접근축(--back-dir, 기본 tcp_z)을 수평으로 눕힌 방향의 반대.
  --dry-run 으로 접근점이 베이스 기준 어느 쪽으로 빠지는지 먼저 확인할 것 (반대면 --back-cm -5).
  예전처럼 저장한 before 자세를 쓰려면 --before right_grap_before.

  python3 tray_grasp_demo.py                 # 한 번, 단계마다 Enter
  python3 tray_grasp_demo.py --back-cm 8     # 접근점을 8 cm 뒤로
  python3 tray_grasp_demo.py --back-dir -x   # '앞'(접근) 방향을 베이스 -x 로 직접 지정 (±tcp_z, ±tcp_x, ±tcp_y, ±x, ±y)
  python3 tray_grasp_demo.py --grasp-back-cm 0.5   # 잡는 목표를 0.5 cm 덜 들어가게 (접근 방향 반대로)
  python3 tray_grasp_demo.py --grasp-dx -0.5       # 잡는 목표를 베이스 x 로 -0.5 cm (dy, dz 도 있음)
  python3 tray_grasp_demo.py --cycle         # 반복 시험: 잡기 → 빼기 → 트레이 제자리에 놓기 → right_standby, 사이클마다 성공 기록
  python3 tray_grasp_demo.py --cycle --yes   # 사이클 사이에만 Enter (단계별 확인 없음)
  python3 tray_grasp_demo.py --close 0.012   # 닫는 그리퍼 값 직접 지정 (기본: right_grap 에 저장된 값)
  python3 tray_grasp_demo.py --speed 0.1     # Cartesian 더 천천히
  python3 tray_grasp_demo.py --dry-run       # 계산(보정량·달성률)만 보고 팔은 안 움직임
  python3 tray_grasp_demo.py --no-comp       # 중력(처짐) 보상 끄기 → 예전처럼 목표값 그대로 보냄
  python3 tray_grasp_demo.py --comp-reset    # 저장된 보상값 버리고 처음부터 다시 학습

중력(처짐) 보상:
  모터는 위치 PD 제어라 중력 토크만큼 목표보다 처진 곳에서 멈춘다 (처짐 = 중력토크 / kp).
  트레이를 들면 토크가 바뀌어 처짐도 바뀌고, 마찰 때문에 같은 목표를 보내도 도착값이 매번 조금씩 다르다.
  그래서 엔코더(/joint_states)로 실제 도착값을 재서 보낼 값을 고치는 바깥 루프를 둔다.
    1) 궤적은 '보낼 값 = 계획 값 + 보상 offset(관절 7개)' 으로 보냄
    2) 끝나면 0.3s 기다렸다 오차 e = 계획 끝값 - 실제값 을 재고, offset += gain * e 로 고쳐 끝점을 다시 보냄
       → 모든 관절 오차가 tol(기본 0.15°) 안에 들거나 iters(기본 4)번까지 반복
    3) offset 은 '빈 손(empty)' / '트레이 든(loaded)' 상태별로 따로 기억, 그리퍼 닫거나 연 직후 상태를 바꾸고 바로 다시 맞춤
    4) 배운 offset 은 ~/openarm_sag_comp.yaml 에 저장 → 다음 실행·사이클은 처음부터 거의 맞는 값으로 시작
  안전: 관절당 offset 최대 ±comp-max-deg(기본 6°), 한 번에 고치는 양 최대 2°. 넘으면 거기서 멈추고 경고.

수평 보정:
  저장한 두 자세의 손끝(TCP) 위치·방향을 FK 로 구한 뒤,
    W0 = before 위치, 높이(z)만 grap 과 같게, 방향은 grap 방향   ← 먼저 높이·방향을 맞추고
    W1 = grap 위치·방향                                        ← 그 높이에서 수평 직선으로 접근
  이 두 점을 MoveIt Cartesian path 로 잇는다. 그래서 트레이 손잡이 쪽으로 들어갈 때 높이·손목 방향이 바뀌지 않는다.
복귀:
  그리퍼는 닫힌 값 그대로 두고, 전부 Cartesian: W1 → W0 (같은 높이로 수평으로 빠짐) → WB (before 위치, 방향은 grap 그대로).
  관절 보간을 안 써서 트레이 기울기가 바뀌지 않음. 도착 관절값은 저장한 before 와 달라도 손끝은 같은 자리 (7자유도).

전제: devices.launch.py (bringup + MoveIt) 실행 중, Mini·safety_filter·policy 끔. 오른팔은 JTC 로 자동 전환(oa_mode.sh 있으면).
venv 끈 터미널에서 실행 (시스템 파이썬).
"""
import argparse
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

p = argparse.ArgumentParser()
p.add_argument('--before', default='', help='저장한 접근 자세 이름 (기본: 없음 = grap 에서 --back-cm 뒤로 계산)')
p.add_argument('--back-cm', type=float, default=5.0, help='접근점: 같은 높이로 뒤로 뺄 거리 (cm)')
p.add_argument('--back-dir', default='tcp_z', help="'앞'(접근) 방향: ±tcp_z|±tcp_x|±tcp_y (손끝 축을 수평으로) 또는 ±x|±y (베이스 축)")
p.add_argument('--pre-dz', type=float, default=-1.0, help='접근점(준비 자세) 높이: 최종 자세 대비 cm (기본 -1 = 1 cm 낮게)')
p.add_argument('--grasp-back-cm', type=float, default=0.0, help='잡는 목표를 접근 반대 방향으로 이만큼 덜 들어가게 (cm, 같은 높이)')
p.add_argument('--grasp-dx', type=float, default=0.0, help='잡는 목표 베이스 x 이동 (cm, + = 더 깊이) [12-19: -1.0 → 0.0]')
p.add_argument('--grasp-dy', type=float, default=-1.5, help='잡는 목표 베이스 y 이동 (cm)')
p.add_argument('--grasp-dz', type=float, default=-1.0)
p.add_argument('--grasp', default='right_grap')
p.add_argument('--file', default='~/openarm_poses.yaml')
p.add_argument('--arm', default='right')
p.add_argument('--base-frame', default='openarm_body_link0')
p.add_argument('--group', default=None, help='기본 <arm>_arm')
p.add_argument('--tcp', default=None, help='기본 openarm_<arm>_hand_tcp')
p.add_argument('--vel', type=float, default=0.3, help='관절 이동 최대 속도 rad/s')
p.add_argument('--speed', type=float, default=0.15, help='Cartesian 속도 배율 (작을수록 느림)')
p.add_argument('--min-frac', type=float, default=0.97, help='Cartesian 달성률이 이보다 낮으면 멈춤')
p.add_argument('--grip-effort', type=float, default=20.0)
p.add_argument('--close', type=float, default=None, help='닫는 그리퍼 값 (기본: grap 자세 저장값, 0.03 이상이면 0.015)')
p.add_argument('--open', type=float, default=0.042, help='여는 그리퍼 값')
p.add_argument('--standby', default='right_standby')
p.add_argument('--to', default='right_receive', help='잡고 뺀 뒤 갈 자세 (빈 문자열이면 뺀 자리에서 멈춤)')
p.add_argument('--to-dx', type=float, default=2.0, help='--to 자세 손끝 베이스 x 이동 (cm, 방향 유지)')
p.add_argument('--to-dy', type=float, default=0.0)
p.add_argument('--to-dz', type=float, default=0.0)
p.add_argument('--stage-cm', type=float, default=8.0, help='준비 자세 가기 전 대기점: 준비 자세보다 이만큼 뒤 (같은 높이·같은 손목 방향), 0 이면 안 씀')
p.add_argument('--retreat-extra-cm', type=float, default=5.0, help='트레이 든 채 뺄 때 접근점보다 더 뺄 거리 (cm)')
p.add_argument('--no-comp', action='store_true', help='중력(처짐) 보상 끄기')
p.add_argument('--comp-tol-deg', type=float, default=0.15, help='보상 목표 오차 (°)')
p.add_argument('--comp-iters', type=int, default=4, help='한 번 도착 후 고치는 최대 횟수')
p.add_argument('--load-wait', type=float, default=1.5, help='잡은 직후 보상 바꿔 버티는 시간 (s)')
p.add_argument('--load-iters', type=int, default=4, help='잡은 직후 제자리 보정 횟수')
p.add_argument('--grip-still', type=float, default=0.6, help='손가락이 이 시간(s) 안 움직이면 잡은 걸로')
p.add_argument('--comp-gain', type=float, default=0.8)
p.add_argument('--comp-max-deg', type=float, default=6.0, help='관절당 offset 한계 (°)')
p.add_argument('--comp-file', default='~/openarm_sag_comp.yaml')
p.add_argument('--comp-reset', action='store_true', help='저장된 보상값 무시')
p.add_argument('--lift-deg', type=float, default=2.0, help='처음(저장값 없을 때) 트레이 든 상태 J7 초기 보정 (°)')
p.add_argument('--cycle', action='store_true', help='반복 시험 모드')
p.add_argument('--cycles', type=int, default=0, help='이 횟수만큼 연속 반복 (사이클 시작 Enter 없음, standby 는 마지막에만)')
p.add_argument('--no-put-back', action='store_true', help='cycle 에서 트레이를 다시 놓지 않고 before 에서 그리퍼만 열기 (사람이 받기)')
p.add_argument('--place-dx', type=float, default=0.0, help='--place-only 놓는 점 = 잡는 점에서 베이스 x 이동 (cm)')
p.add_argument('--place-dy', type=float, default=1.0, help='놓는 점 y 이동 (cm, + = 왼쪽) [12-19]')
p.add_argument('--place-dz', type=float, default=1.0, help='놓는 점 z 이동 (cm, + = 위) [12-19]')
p.add_argument('--place-open', type=float, default=0.034, help='--place-only 놓을 때 그리퍼 여는 값 (작게 열어 트레이 안 치게, 다 열기 = --open 0.042) [12-19]')
p.add_argument('--place-only', action='store_true', help='트레이 든 채(right_receive 근처)에서 시작: 빼둔 점 → 수평 접근해 거치대에 놓기 → 그리퍼 열기 → 빼기 → --standby')
p.add_argument('--log', default='~/tray_grasp_log.csv')
p.add_argument('--yes', action='store_true')
p.add_argument('--dry-run', action='store_true')
a = p.parse_args()
if a.cycles:
    a.cycle = True
ARM = a.arm
GROUP = a.group or f'{ARM}_arm'
TCP = a.tcp or f'openarm_{ARM}_hand_tcp'
JOINTS = [f'openarm_{ARM}_joint{i}' for i in range(1, 8)]


def load_pose(name):
    path = os.path.expanduser(a.file)
    pz = (yaml.safe_load(open(path)) or {}).get(name)
    if not pz:
        sys.exit(f"'{name}' 가 {path} 에 없음")
    vals = pz['positions']
    return np.array(vals[:7], dtype=float), (float(vals[7]) if len(vals) > 7 else None)


def ask(msg):
    if not a.yes and not a.dry_run:
        input(f'  {msg}  (Enter = 실행, Ctrl+C = 중단) ')


def quat_angle_deg(q1, q2):
    d = abs(q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w)
    return math.degrees(2 * math.acos(min(1.0, d)))


class Demo(Node):
    def __init__(self):
        super().__init__('tray_grasp_demo')
        self.fk = self.create_client(GetPositionFK, '/compute_fk')
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.ikc = self.create_client(GetPositionIK, '/compute_ik')
        self.jtc = ActionClient(self, FollowJointTrajectory, f'/{ARM}_joint_trajectory_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, GripperCommand, f'/{ARM}_gripper_controller/gripper_cmd')
        self.q = {}
        self.off = np.zeros(7)                   # 지금 보낼 때 더하는 관절 보상 (rad)
        self.state = 'empty'
        self.offs = {'empty': np.zeros(7), 'loaded': np.zeros(7)}
        self.offs['loaded'][6] = math.radians(a.lift_deg)
        self.comp_path = os.path.expanduser(a.comp_file)
        if not a.comp_reset and os.path.exists(self.comp_path):
            d = yaml.safe_load(open(self.comp_path)) or {}
            for k in self.offs:
                if k in d.get(ARM, {}):
                    self.offs[k] = np.radians(np.array(d[ARM][k], dtype=float))
            print(f'[보상] 저장값 불러옴 {self.comp_path}: ' +
                  ', '.join(f'{k} {np.round(np.degrees(v), 2).tolist()}' for k, v in self.offs.items()))
        if not a.no_comp:
            self.off = self.offs['empty'].copy()
        self.last_target = None
        self.create_subscription(JointState, '/joint_states', lambda m: self.q.update(zip(m.name, m.position)), 10)

    def wait(self, fut, t=10.0):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=t)
        if not fut.done():
            raise RuntimeError('응답 시간 초과')
        return fut.result()

    def cur(self):
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
        return np.array([self.q[j] for j in JOINTS])   # 실제 엔코더 값 (보상 후엔 계획값과 거의 같음)

    def fk_pose(self, qv):
        r = GetPositionFK.Request()
        r.header.frame_id = a.base_frame
        r.fk_link_names = [TCP]
        r.robot_state.joint_state = JointState(name=JOINTS, position=[float(v) for v in qv])
        res = self.wait(self.fk.call_async(r))
        if res.error_code.val != 1 or not res.pose_stamped:
            raise RuntimeError(f'FK 실패 (base {a.base_frame}, tcp {TCP})')
        return res.pose_stamped[0].pose

    def ik(self, pose, seed):
        r = GetPositionIK.Request()
        r.ik_request.group_name = GROUP
        r.ik_request.ik_link_name = TCP
        r.ik_request.pose_stamped.header.frame_id = a.base_frame
        r.ik_request.pose_stamped.pose = pose
        r.ik_request.robot_state.joint_state = JointState(name=JOINTS, position=[float(v) for v in seed])
        r.ik_request.avoid_collisions = False
        r.ik_request.timeout = Duration(sec=0, nanosec=500_000_000)
        res = self.wait(self.ikc.call_async(r))
        if res.error_code.val != 1:
            raise RuntimeError(f'접근점 IK 실패 (code {res.error_code.val}) — --back-cm 줄이거나 --back-dir 확인')
        d = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return np.array([d[j] for j in JOINTS])

    def cartesian(self, start_q, waypoints):
        r = GetCartesianPath.Request()
        r.header.frame_id = a.base_frame
        r.group_name = GROUP
        r.link_name = TCP
        r.start_state.joint_state = JointState(name=JOINTS, position=[float(v) for v in start_q])
        r.waypoints = waypoints
        r.max_step = 0.005
        r.jump_threshold = 0.0
        r.avoid_collisions = False
        res = self.wait(self.cart.call_async(r))
        return res.fraction, res.solution.joint_trajectory

    def run_traj(self, jt, settle=False):
        idx = [jt.joint_names.index(j) for j in JOINTS]
        target = np.array([jt.points[-1].positions[i] for i in idx], dtype=float)
        self._send(jt)
        self.last_target = target
        if settle and not a.no_comp:
            self.settle(target)

    def _send(self, jt):
        if np.any(self.off):
            idx = [jt.joint_names.index(j) for j in JOINTS]
            for pt in jt.points:
                pos = list(pt.positions)
                for k, i in enumerate(idx):
                    pos[i] += float(self.off[k])
                pt.positions = pos
        g = FollowJointTrajectory.Goal()
        g.trajectory = jt
        gh = self.wait(self.jtc.send_goal_async(g))
        if not gh.accepted:
            raise RuntimeError('JTC 가 궤적을 거부 (오른팔 JTC 모드인지 확인)')
        res = self.wait(gh.get_result_async(), t=120.0)
        if res.result.error_code != 0:
            raise RuntimeError(f'궤적 실행 실패 error_code {res.result.error_code}')

    def joint_move(self, target, label, settle=False):
        q0 = self.cur()
        T = max(1.5, float(np.max(np.abs(target - q0))) / a.vel)
        jt = JointTrajectory(joint_names=JOINTS)
        n = 20
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)
            t = T * k / n
            jt.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in q0 + (target - q0) * s],
                time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        print(f'  → {label}: 최대 {math.degrees(float(np.max(np.abs(target - q0)))):.1f}°, {T:.1f}s')
        self.run_traj(jt, settle=settle)

    def _hold(self, target, t=0.4):
        jt = JointTrajectory(joint_names=JOINTS)
        jt.points.append(JointTrajectoryPoint(positions=[float(v) for v in target],
                                              time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        self._send(jt)

    def settle(self, target):
        # 끝점에서 실제값을 재서 offset 을 고치고 다시 보냄
        tol, lim, step = math.radians(a.comp_tol_deg), math.radians(a.comp_max_deg), math.radians(2.0)
        e = None
        for k in range(a.comp_iters + 1):
            time.sleep(0.25)
            e = target - self.cur()
            if np.max(np.abs(e)) < tol or k == a.comp_iters:
                break
            d = np.clip(a.comp_gain * e, -step, step)
            new = np.clip(self.off + d, -lim, lim)
            if np.any(np.abs(self.off + d) > lim):
                print(f'  [보상] 경고: offset 한계 ±{a.comp_max_deg}° 도달 (관절 '
                      f'{[i + 1 for i in np.where(np.abs(self.off + d) > lim)[0]]}) — 걸림/충돌 아닌지 확인')
            self.off = new
            self._hold(target)
        self.offs[self.state] = self.off.copy()
        j = int(np.argmax(np.abs(e)))
        print(f'  [보상 {self.state}] 최대 오차 J{j + 1} {math.degrees(e[j]):+.2f}°, offset '
              f'{np.round(np.degrees(self.off), 2).tolist()}')

    def set_load(self, state, label):
        # 그리퍼 닫기/열기 직후: 상태별 offset 으로 바꿔 지금 목표를 다시 잡음
        if a.no_comp:
            return
        self.state = state
        self.off = self.offs[state].copy()
        target = self.last_target if self.last_target is not None else self.cur()
        print(f'  → {label}: 보상 상태 {state}')
        self._hold(target, max(0.2, a.load_wait))
        it = a.comp_iters
        a.comp_iters = min(it, a.load_iters)
        try:
            self.settle(target)
        finally:
            a.comp_iters = it

    def save_comp(self):
        if a.no_comp:
            return
        d = {}
        if os.path.exists(self.comp_path):
            d = yaml.safe_load(open(self.comp_path)) or {}
        d[ARM] = {k: [round(float(x), 3) for x in np.degrees(v)] for k, v in self.offs.items()}
        yaml.safe_dump(d, open(self.comp_path, 'w'))
        print(f'[보상] 저장 → {self.comp_path}')

    def scaled(self, jt):
        for pt in jt.points:
            t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) / a.speed
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            pt.velocities = [v * a.speed for v in pt.velocities]
            pt.accelerations = [v * a.speed * a.speed for v in pt.accelerations]
        jt.header.stamp.sec, jt.header.stamp.nanosec = 0, 0
        return jt

    def gripper(self, v, label):
        g = GripperCommand.Goal()
        g.command.position = float(v)
        g.command.max_effort = a.grip_effort
        print(f'  → 그리퍼 {label} {v:.3f}')
        gh = self.wait(self.grip.send_goal_async(g))
        if gh.accepted:
            # 트레이를 쥐면 손가락이 막혀서 목표값에 못 가 결과가 늦거나 안 올 수 있음 → 기다리다 손가락이 멈췄으면 잡은 것으로 보고 진행
            fut = gh.get_result_async()
            fin = f'openarm_{ARM}_finger_joint1'
            t0, last, still = time.time(), None, 0.0
            while not fut.done() and time.time() - t0 < 8.0:
                rclpy.spin_once(self, timeout_sec=0.05)
                v_now = self.q.get(fin)
                if v_now is not None and last is not None and abs(v_now - last) < 2e-4:
                    still += 0.05
                else:
                    still = 0.0
                last = v_now
                if time.time() - t0 > 1.0 and still > a.grip_still:
                    print(f'  그리퍼 멈춤 (손가락 {v_now:.4f}) → 잡은 것으로 보고 진행')
                    break
            if not fut.done() and still <= a.grip_still:
                print(f'  그리퍼 결과 안 옴 (8s, 손가락 {self.q.get(fin, float("nan")):.4f}) → 그대로 진행')
        time.sleep(0.3)


def main():
    q_b, g_b = load_pose(a.before) if a.before else (None, None)
    q_g, g_g = load_pose(a.grasp)
    q_s, _ = load_pose(a.standby) if a.cycle else (None, None)
    q_r, _ = load_pose(a.to) if a.to else (None, None)
    close = a.close if a.close is not None else g_g
    if close is None or close >= 0.03:
        print(f'  {a.grasp} 에 저장된 그리퍼 값 {close} 은 열린 값 → 0.015 로 닫음 (--close 로 바꿀 수 있음)')
        close = 0.015
    print(f'그리퍼: 열기 {a.open:.3f} / 닫기 {close:.3f}')

    mode_sh = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'oa_mode.sh')
    if os.path.exists(mode_sh) and not a.dry_run:
        # 이미 JTC 면 전환 안 함 (ros2 CLI 로 매번 바꾸면 몇 초씩 걸림)
        st = subprocess.run(['bash', '-c', f'ros2 control list_controllers 2>/dev/null | grep -E "^{ARM}_joint_trajectory_controller"'],
                            capture_output=True, text=True).stdout
        if 'active' not in st.split():
            subprocess.run(['bash', mode_sh, ARM, 'jtc'])

    rclpy.init()
    n = Demo()
    for c, name in ((n.fk, '/compute_fk'), (n.cart, '/compute_cartesian_path'), (n.ikc, '/compute_ik')):
        if not c.wait_for_service(timeout_sec=5.0):
            sys.exit(f'{name} 없음 (MoveIt 실행 확인)')
    if not a.dry_run and not n.jtc.wait_for_server(timeout_sec=5.0):
        sys.exit(f'/{ARM}_joint_trajectory_controller 없음 → ./oa_mode.sh {ARM} jtc')

    # ---- 접근점: 저장 자세가 없으면 grap 에서 같은 높이로 뒤로 뺀 점을 계산
    pg = n.fk_pose(q_g)
    if True:
        o = pg.orientation
        R = np.array([[1 - 2 * (o.y ** 2 + o.z ** 2), 2 * (o.x * o.y - o.z * o.w), 2 * (o.x * o.z + o.y * o.w)],
                      [2 * (o.x * o.y + o.z * o.w), 1 - 2 * (o.x ** 2 + o.z ** 2), 2 * (o.y * o.z - o.x * o.w)],
                      [2 * (o.x * o.z - o.y * o.w), 2 * (o.y * o.z + o.x * o.w), 1 - 2 * (o.x ** 2 + o.y ** 2)]])
        base = {'x': [1, 0, 0], '-x': [-1, 0, 0], 'y': [0, 1, 0], '-y': [0, -1, 0]}
        sgn = -1.0 if a.back_dir.startswith('-') else 1.0
        key = a.back_dir.lstrip('+-')
        if key in ('x', 'y'):
            fwd = sgn * np.array(base[key], dtype=float)
        else:
            fwd = sgn * R[:, 'xyz'.index(key[-1])].copy()
        tilt = math.degrees(math.asin(min(1.0, abs(fwd[2]) / np.linalg.norm(fwd))))
        fwd[2] = 0.0
        if np.linalg.norm(fwd) < 0.3:
            sys.exit(f'{a.back_dir} 축이 거의 수직이라 수평 방향을 못 정함 → --back-dir 다른 축 (tcp_x, tcp_y, -x ...)')
        fwd /= np.linalg.norm(fwd)
        # 잡는 목표 미세 이동: 접근 반대로 grasp-back-cm + 베이스 dx/dy/dz
        sh = -fwd * a.grasp_back_cm / 100 + np.array([a.grasp_dx, a.grasp_dy, a.grasp_dz]) / 100
        if np.linalg.norm(sh) > 1e-6:
            pg2 = Pose()
            pg2.orientation = pg.orientation
            pg2.position.x = pg.position.x + sh[0]
            pg2.position.y = pg.position.y + sh[1]
            pg2.position.z = pg.position.z + sh[2]
            q_g = n.ik(pg2, q_g)
            pg = n.fk_pose(q_g)
            print(f'[잡는 목표] {a.grasp} 에서 베이스 기준 dx {sh[0] * 100:+.2f} dy {sh[1] * 100:+.2f} dz {sh[2] * 100:+.2f} cm 옮김')
    if q_b is None:
        # grap 에서 뒤로 Cartesian 직선을 계산해 끝 관절값을 접근점으로 (IK 보다 grap 과 이어진 해가 나옴)
        # 못 가면 거리 줄여서 재시도, 그래도 안 되면 IK
        q_b = None
        for cm in [a.back_cm] + [d for d in (4.0, 3.0, 2.0, 1.5) if d < abs(a.back_cm)]:
            cm = math.copysign(cm, a.back_cm)
            pb = Pose()
            pb.orientation = pg.orientation
            pb.position.x = pg.position.x - fwd[0] * cm / 100
            pb.position.y = pg.position.y - fwd[1] * cm / 100
            pb.position.z = pg.position.z + a.pre_dz / 100
            f_b, jt_b = n.cartesian(q_g, [pb])
            if f_b >= 0.99 and jt_b.points:
                idx = [jt_b.joint_names.index(j) for j in JOINTS]
                q_b = np.array([jt_b.points[-1].positions[i] for i in idx])
                how = 'Cartesian'
            else:
                try:
                    q_b = n.ik(pb, q_g)
                    how = 'IK'
                except RuntimeError:
                    q_b = None
            if q_b is not None:
                break
            print(f'  접근점 {cm:.1f} cm 실패 (직선 {f_b * 100:.0f}%, IK 해 없음) → 줄여서 다시')
        if q_b is None:
            sys.exit(f'접근점을 못 구함 — 그 방향({a.back_dir})으로는 팔이 못 감. 도달 범위 끝이면 --back-dir 반대 '
                     f'또는 right_grap 을 몸 쪽으로 다시 저장')
        jump = math.degrees(float(np.max(np.abs(q_b - q_g))))
        print(f'[접근점] {cm:.1f} cm 뒤 ({how}): 베이스 기준 dx {-fwd[0] * cm:+.1f} cm, dy {-fwd[1] * cm:+.1f} cm, dz {a.pre_dz:+.1f} cm '
              f'(관절 변화 최대 {jump:.1f}°)')
        if jump > 30:
            sys.exit('접근점 관절이 grap 에서 너무 멀어 (다른 팔 구성) → --back-cm 줄이기')
        a.before = f'접근점({cm:.1f}cm 뒤)'
    pb = n.fk_pose(q_b)
    # ---- 대기점: 준비 자세에서 같은 높이·같은 손목 방향으로 stage-cm 뒤. 여기서 손목을 다 맞춘 뒤 직선으로 앞으로
    q_st, ps = None, None
    if a.stage_cm > 0:
        for cm in (a.stage_cm, a.stage_cm * 0.75, a.stage_cm * 0.5):
            ps = Pose()
            ps.orientation = pg.orientation
            ps.position.x = pb.position.x - fwd[0] * cm / 100
            ps.position.y = pb.position.y - fwd[1] * cm / 100
            ps.position.z = pb.position.z
            f_s, jt_s = n.cartesian(q_b, [ps])
            if f_s >= 0.99 and jt_s.points:
                idx = [jt_s.joint_names.index(j) for j in JOINTS]
                q_st = np.array([jt_s.points[-1].positions[i] for i in idx])
                break
        if q_st is None:
            print('[대기점] 준비 자세 뒤로 직선을 못 만듦 → 대기점 없이 준비 자세로 바로 (손목이 가는 길에 바뀔 수 있음)')
        else:
            print(f'[대기점] 준비 자세 {cm:.1f} cm 뒤, 손목 방향은 잡는 자세와 같음 → 여기서 직선으로 준비 자세까지')
    # ---- 수평 보정 계산
    w0 = Pose()
    # 계산한 접근점이면 그 높이 그대로 (접근점 → 최종 자세 직선), 저장한 before 면 grap 높이로 맞춘 뒤 수평
    w0.position.x, w0.position.y = pb.position.x, pb.position.y
    w0.position.z = pb.position.z if a.before.startswith('접근점') else pg.position.z
    w0.orientation = pg.orientation
    w1 = pg
    wb = Pose()                                  # 빼고 난 뒤: before 위치, 방향은 grap 그대로 (트레이 기울기 유지)
    wb.position = pb.position
    wb.orientation = pg.orientation
    wh = Pose()                                  # 트레이 든 채 빼는 점: 잡은 높이로 수평, 접근점보다 retreat-extra-cm 더 뒤
    back_total = math.hypot(pb.position.x - pg.position.x, pb.position.y - pg.position.y) * 100 + a.retreat_extra_cm
    wh.position.x = pg.position.x - fwd[0] * back_total / 100
    wh.position.y = pg.position.y - fwd[1] * back_total / 100
    wh.position.z = pg.position.z
    wh.orientation = pg.orientation
    dz = (pg.position.z - pb.position.z) * 100
    dxy = math.hypot(pg.position.x - pb.position.x, pg.position.y - pb.position.y) * 100
    print(f'[보정] before → grap: 수평 {dxy:.1f} cm, 높이 차 {dz:+.1f} cm, 손끝 방향 차 '
          f'{quat_angle_deg(pb.orientation, pg.orientation):.1f}°')
    print(f'       → before 에서 높이 {dz:+.1f} cm·방향을 먼저 맞추고, 그 높이에서 수평으로 {dxy:.1f} cm 접근')
    frac_in, jt_in = n.cartesian(q_b, [w0, w1])
    print(f'[계획] 접근 Cartesian 달성률 {frac_in * 100:.1f}% ({len(jt_in.points)} 점)')
    pr = None
    if q_r is not None:
        pr = n.fk_pose(q_r)
        if a.to_dx or a.to_dy or a.to_dz:
            pr.position.x += a.to_dx / 100
            pr.position.y += a.to_dy / 100
            pr.position.z += a.to_dz / 100
            q_r = n.ik(pr, q_r)
            print(f'[보정] {a.to} 손끝 x {a.to_dx:+.1f} y {a.to_dy:+.1f} z {a.to_dz:+.1f} cm (방향 유지)')
        f_r, _ = n.cartesian(q_g, [wh, pr])
        print(f'[계획] 잡은 뒤 {a.to}: 수평으로 빠진 뒤 Cartesian, 달성률 {f_r * 100:.1f}%, '
              f'손끝 방향 변화 {quat_angle_deg(pg.orientation, pr.orientation):.1f}° (트레이 기울기 변화)')
    if a.dry_run:
        print('dry-run: 여기까지 (팔 안 움직임)')
        return
    if frac_in < a.min_frac:
        sys.exit(f'접근 경로를 끝까지 못 감 ({frac_in * 100:.1f}%) — before/grap 자세 확인')

    def approach(holding=False):
        wps = [wh, w1] if holding else [w0, w1]      # 트레이 든 채 놓으러 갈 땐 빼둔 점 → 잡은 높이로 수평
        f, jt = n.cartesian(n.cur(), wps)            # 실제 도착 자세에서 다시 계획
        if holding and f < a.min_frac and q_wh[0] is not None:
            print(f'  receive → 빼둔 점 직선 {f * 100:.0f}% → 빼둔 점까지는 관절 이동, 거기서 수평 접근')
            n.joint_move(q_wh[0], '빼둔 점')
            f, jt = n.cartesian(n.cur(), [w1])
        if f < a.min_frac:
            raise RuntimeError(f'접근 경로 {f * 100:.1f}%')
        n.run_traj(n.scaled(jt), settle=True)
        e = n.fk_pose(n.cur())
        err = math.dist((e.position.x, e.position.y, e.position.z),
                        (w1.position.x, w1.position.y, w1.position.z)) * 100
        print(f'  도착: grap 까지 {err:.1f} cm')
        return err

    def retreat(label):
        # 전부 Cartesian: grap → (같은 높이로 수평) w0 → (before 높이로) wb. 손끝 방향은 grap 그대로 유지
        holding = n.state == 'loaded' or a.no_comp and label.endswith('(그리퍼 닫힌 채)')
        f, jt = n.cartesian(n.cur(), [wh] if holding else [w0, wb])
        if f >= a.min_frac:
            n.run_traj(n.scaled(jt))
            e = n.fk_pose(n.cur())
            print(f'  {label}: before 위치까지 {math.dist((e.position.x, e.position.y, e.position.z), (pb.position.x, pb.position.y, pb.position.z)) * 100:.1f} cm, '
                  f'방향 유지 오차 {quat_angle_deg(e.orientation, pg.orientation):.1f}°')
        else:
            print(f'  Cartesian 빼기 {f * 100:.1f}% → 관절 이동으로 대신 (이때는 방향 유지 안 됨)')
            n.joint_move(q_b, label)

    q_wh = [None]                                # 트레이 든 채 빼둔 점의 관절값 (놓으러 돌아올 때 씀)

    def one(c):
        print(f'\n[1] 잡기 전 자세 ({a.before}), 그리퍼 열기')
        ask('이동')
        n.gripper(a.open, '열기')
        n.state = 'empty'
        if not a.no_comp:
            n.off = n.offs['empty'].copy()
        if q_st is not None and np.max(np.abs(n.cur() - q_b)) > math.radians(2):
            n.joint_move(q_st, '대기점 (손목 방향 먼저 맞춤)')
            f, jt = n.cartesian(n.cur(), [pb])
            if f >= a.min_frac:
                print(f'  대기점 → 준비 자세 직선 {f * 100:.0f}%')
                n.run_traj(n.scaled(jt))
            else:
                print(f'  직선 {f * 100:.0f}% → 관절 이동')
                n.joint_move(q_b, a.before)
        else:
            n.joint_move(q_b, a.before)
        print('\n[2] 높이·방향 맞추고 수평 접근')
        ask('Cartesian 접근')
        err = approach()
        print(f'\n[3] 잡기 (그리퍼 {close:.3f})')
        ask('닫기')
        n.gripper(close, '닫기')
        n.set_load('loaded', '트레이 무게 보상')
        print(f'\n[4] 그리퍼 닫은 채 잡은 높이로 수평으로 {back_total:.1f} cm 빼기')
        ask('빼기')
        retreat(f'{back_total:.0f} cm 뒤 (그리퍼 닫힌 채)')
        q_wh[0] = n.last_target.copy() if n.last_target is not None else n.cur()
        if pr is not None:
            print(f'\n[4b] {a.to} 로')
            ask(f'{a.to} 로')
            f, jt = n.cartesian(n.cur(), [pr])
            if f >= a.min_frac:
                print(f'  Cartesian {f * 100:.0f}%')
                n.run_traj(n.scaled(jt), settle=True)
            else:
                print(f'  Cartesian {f * 100:.0f}% → 관절 이동')
                n.joint_move(q_r, a.to, settle=True)
            e = n.fk_pose(n.cur())
            print(f'  {a.to} 도착: 위치 차 {math.dist((e.position.x, e.position.y, e.position.z), (pr.position.x, pr.position.y, pr.position.z)) * 100:.1f} cm, '
                  f'방향 차 {quat_angle_deg(e.orientation, pr.orientation):.1f}°')
        if not a.cycle:
            return err
        if a.no_put_back:
            print('\n[5] 트레이를 받아 주세요')
            ask('그리퍼 열기')
            n.gripper(a.open, '열기')
            n.set_load('empty', '빈 손 보상')
        else:
            print('\n[5] 트레이 제자리에 놓기: 다시 수평 접근 → 열기 → 빼기')
            ask('놓기')
            approach(holding=True)
            n.gripper(a.open, '열기')
            n.set_load('empty', '빈 손 보상')
            retreat(a.before)
        if a.cycles and c < a.cycles:
            print(f'\n[6] 다음 사이클로 (standby 는 마지막에)')
            return err
        print(f'\n[6] {a.standby} 로')
        n.joint_move(q_s, a.standby)
        return err

    if a.place_only:
        # 잡을 때 길(receive ← 빼둔 점 ← 잡는 점)을 거꾸로: 빼둔 점 → 잡은 높이로 수평 접근 → 열기 → 빼기 → standby
        q_s, _ = load_pose(a.standby)
        failed = False
        try:
            n.state = 'loaded'
            if not a.no_comp:
                n.off = n.offs['loaded'].copy()
            dpl = np.array([a.place_dx, a.place_dy, a.place_dz]) / 100
            if np.any(dpl):
                def _sh(ps):
                    q2 = Pose()
                    q2.orientation = ps.orientation
                    q2.position.x, q2.position.y, q2.position.z = ps.position.x + dpl[0], ps.position.y + dpl[1], ps.position.z + dpl[2]
                    return q2
                # 접근·놓기·빼기 점 모두 같이 옮김 (놓은 뒤 빼면서 내려가 트레이에 걸리지 않게)
                w0, w1, wh, wb = _sh(w0), _sh(w1), _sh(wh), _sh(wb)
                print(f'[놓는 점] 잡는 점에서 x {a.place_dx:+.1f} y {a.place_dy:+.1f} z {a.place_dz:+.1f} cm')
            try:
                q_wh[0] = n.ik(wh, q_g)
            except RuntimeError:
                pass
            print(f'\n[놓기 1] 트레이 든 채 빼둔 점({back_total:.0f} cm 뒤) → 잡은 높이로 수평 접근')
            ask('놓으러 가기')
            approach(holding=True)
            print(f'\n[놓기 2] 그리퍼 열기')
            ask('열기')
            n.gripper(a.place_open, f'조금 열기 ({a.place_open:.3f})')
            n.set_load('empty', '빈 손 보상')
            print(f'\n[놓기 3] 수평으로 빼기 → {a.standby}')
            retreat(a.before)
            n.joint_move(q_s, a.standby)
            n.save_comp()
            print('\n끝. 트레이 거치대에 놓고 standby')
        except (KeyboardInterrupt, RuntimeError, EOFError) as ex:
            print(f'\n중단: {ex}')
            failed = True
        finally:
            n.destroy_node()
            rclpy.try_shutdown()
        if failed:
            sys.exit(1)
        return

    log = os.path.expanduser(a.log)
    new = not os.path.exists(log)
    c = 0
    try:
        while True:
            c += 1
            if a.cycles and c > a.cycles:
                print(f'\n{a.cycles} 사이클 끝')
                break
            if a.cycle:
                print(f'\n========== 사이클 {c}{f" / {a.cycles}" if a.cycles else ""} ==========')
                if not a.cycles and input('  Enter = 시작, q = 끝: ').strip().lower() == 'q':
                    break
            t0 = time.time()
            err = one(c)
            n.save_comp()
            if not a.cycle:
                print('\n끝. 그리퍼는 닫힌 값 유지')
                break
            ok = input('  성공했어? (y/n, 메모는 뒤에 띄어 쓰기) ').strip()
            with open(log, 'a') as f:
                if new:
                    f.write('time,cycle,ok,approach_err_cm,duration_s,note\n')
                    new = False
                f.write(f'{time.strftime("%Y-%m-%d %H:%M:%S")},{c},{ok[:1]},{err:.2f},{time.time() - t0:.1f},'
                        f'"{ok[1:].strip()}"\n')
            print(f'  기록 → {log}')
    except (KeyboardInterrupt, RuntimeError, EOFError) as ex:
        print(f'\n중단: {ex}')
        failed = True
    else:
        failed = False
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
    if failed:
        sys.exit(1)


if __name__ == '__main__':
    main()
