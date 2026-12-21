#!/usr/bin/env python3
"""오른팔: right_hang_start 에서 시작 → 위에서 내려가 right_take_before 에서 공구 집기 → 다시 right_hang_start.

right_take_before = 그리퍼만 닫으면 공구가 잡히는 자세.
흐름
  0) (지금 자세) → right_hang_start, 그리퍼 열기 (--open 0.021 = 반만). 닫기는 --close-s 2 s 동안 천천히 끝까지(공구에 막히면 거기서 조금만 더)   (이미 3° 안이면 생략)
  잡는 자리 = right_take_before 손끝 + (--grasp-dx 2, --grasp-dz -1 cm), 방향 유지
  1) hang_start → 접근점 (잡는 자리 바로 위 --approach-cm 12, 손끝 방향 같음)   ← 먼저 들어 올리는 경로 우선(--go-order)
  2) 접근점 → before : 수직으로 내려가는 직선 (Cartesian)
  3) 그리퍼 닫기 (손가락이 멈추면 잡은 것으로 봄)
  4) before → 접근점 : 공구 든 채 수직으로 올라오는 직선
  5) 접근점 → right_hang_start                                                     ← 뒤로 안 가는 경로

뒤로 안 가는 경로 (노트북 거치대)
  1)·5) 마다 후보를 만들어 검사하고 통과한 첫 번째를 씀 (순서 --order):
       joint : 관절 보간 그대로
       lift  : 출발점에서 손끝을 --lift-cm 위로 직선 → 관절 보간
       fwd   : 위로 --lift-cm + 앞으로 --fwd-cm 직선 → 관절 보간
       cart  : 위로 → 도착점 위 → 도착점까지 전부 직선, 마지막에 저장 관절값으로 작게 맞춤
  검사: 팔꿈치~손끝 링크 위치를 경로 위 여러 점에서 FK 로 구해, --back-axis 방향(기본 -x = 몸 뒤쪽)으로
  출발/도착 자세 중 더 뒤쪽인 값보다 --back-tol-cm 넘게 가면 탈락. --back-limit 은 절대 한계 (베이스 m).
  --dry-run 으로 표를 먼저 보고, 노트북 쪽이 -x 가 아니면 --back-axis 를 바꿀 것 (±x, ±y).

  python3 take_to_hang.py --dry-run                 # 계산·검사 표만 (팔 안 움직임)
  python3 take_to_hang.py                           # 확인 없이 한 번에 (= oa_take)
  python3 take_to_hang.py --step                    # 단계마다 Enter
  python3 take_to_hang.py --hang                    # 집고 hang_start 도착 후 걸기 ACT 까지 (= oa_take_hang)
  python3 take_to_hang.py --tool hammer             # right_*_hammer 자세 우선
  python3 take_to_hang.py --approach-cm 10          # 10 cm 위에서 내려가기
  python3 take_to_hang.py --approach-dir tcp_z      # 수직 대신 그리퍼 축 방향으로 들어가기

전제: devices.launch.py (bringup + MoveIt) 실행 중, Mini·safety_filter·policy 끔. 오른팔은 JTC 로 자동 전환.
venv 끈 터미널에서 실행 (시스템 파이썬). 자세 파일 ~/openarm_poses.yaml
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
from moveit_msgs.srv import GetCartesianPath, GetPositionFK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

p = argparse.ArgumentParser()
p.add_argument('--tool', default='', help='있으면 <자세>_<tool> 을 먼저 찾음')
p.add_argument('--before', default='right_take_before', help='그리퍼만 닫으면 잡히는 자세')
p.add_argument('--start', default='right_hang_start', help='시작·끝 자세')
p.add_argument('--approach-cm', type=float, default=12.0, help='접근점: before 위로 이만큼 (들어가는 방향 반대로)')
p.add_argument('--approach-dir', default='down', help='before 로 들어가는 방향: down(수직)|tcp_z(그리퍼 축)|±x|±y|±z')
p.add_argument('--lift-cm', type=float, default=8.0, help='lift/fwd/cart 후보: 먼저 위로 올릴 거리')
p.add_argument('--fwd-cm', type=float, default=5.0, help='fwd 후보: 위로 올리면서 앞(+back-axis 반대)으로 갈 거리')
p.add_argument('--order', default='joint,lift,fwd,cart', help='접근점 → hang_start 후보 순서 (통과한 첫 번째 사용)')
p.add_argument('--go-order', default='high,cart,lift,fwd,joint',
               help='hang_start → 접근점 후보 순서. high = 위로 들고 → 접근점 위 같은 높이로(관절) → 수직으로 내려감, '
                    'cart = 위로 들고 → 그 높이로 수평 직선 → 내려감 (12-21 기본: AMR 안 부딪치게)')
p.add_argument('--cart-fix-deg', type=float, default=45.0,
               help='cart 후보: 직선 끝 관절과 저장 접근 자세 차이 허용 (그 사이 관절 보간도 뒤 넘침·낮게 휨 검사를 받음)')
p.add_argument('--go-dip-cm', type=float, default=1.0,
               help='hang_start → 접근점: 손끝이 출발·접근점 중 낮은 쪽보다 이만큼 넘게 내려가는 경로는 버림 (AMR 쪽으로 낮게 휘는 것 방지)')
p.add_argument('--grasp-dx', type=float, default=4.0, help='잡는 자리: 저장한 before 손끝에서 베이스 x 이동 (cm) [12-20]')
p.add_argument('--grasp-dy', type=float, default=0.0)
p.add_argument('--grasp-dz', type=float, default=-1.0, help='잡는 자리 z 이동 (cm, - = 아래) [12-20]')
p.add_argument('--back-axis', default='-x', help="'뒤' 방향 (노트북 쪽): ±x|±y (베이스 openarm_body_link0)")
p.add_argument('--back-tol-cm', type=float, default=2.0, help='시작/끝 자세보다 이만큼까지는 더 뒤로 가도 허용')
p.add_argument('--back-limit', type=float, default=None, help='절대 한계 (베이스 좌표 m, back-axis 방향으로 이 값 너머 금지)')
p.add_argument('--links', default='openarm_right_link4,openarm_right_link5,openarm_right_link6,openarm_right_link7,'
               'openarm_right_hand,openarm_right_hand_tcp', help='검사 링크 (없는 이름은 자동 제외)')
p.add_argument('--close', type=float, default=0.0, help='닫는 목표 (기본 0.0 = 끝까지) [12-20: 저장값 안 씀]')
p.add_argument('--close-s', type=float, default=2.0, help='닫는 데 걸리는 시간 (s, 클수록 천천히)')
p.add_argument('--squeeze', type=float, default=0.003, help='공구에 막혀 멈추면 그 자리보다 이만큼만 더 닫고 유지 (꽉 조이지 않게)')
p.add_argument('--open', type=float, default=0.021, help='여는 값 (다 열기 0.042) [12-20: 반만]')
p.add_argument('--grip-effort', type=float, default=20.0)
p.add_argument('--grip-still', type=float, default=0.6)
p.add_argument('--vel', type=float, default=0.3, help='관절 이동 최대 속도 rad/s')
p.add_argument('--speed', type=float, default=0.15, help='Cartesian 속도 배율')
p.add_argument('--min-frac', type=float, default=0.97)
p.add_argument('--file', default='~/openarm_poses.yaml')
p.add_argument('--base-frame', default='openarm_body_link0')
p.add_argument('--hang', action='store_true', help='hang_start 도착 후 걸기 ACT 까지 이어서 (hang_demo.py --holding --auto)')
p.add_argument('--hang-model', default='outputs/train/act_hang_hammer_v2/checkpoints/last/pretrained_model',
               help='걸기 모델 (edu_openarm 기준, 없으면 hang_demo 기본 act_hang_<tool>)')
p.add_argument('--hang-args', default='', help='hang_demo.py 에 그대로 넘길 옵션 (예: "--timeout 40")')
p.add_argument('--step', action='store_true', help='단계마다 Enter (기본: 확인 없이 한 번에)')
p.add_argument('--dry-run', action='store_true')
a = p.parse_args()

ARM = 'right'
GROUP = f'{ARM}_arm'
TCP = f'openarm_{ARM}_hand_tcp'
JOINTS = [f'openarm_{ARM}_joint{i}' for i in range(1, 8)]
FIN = f'openarm_{ARM}_finger_joint1'


def poses_db():
    return yaml.safe_load(open(os.path.expanduser(a.file))) or {}


def find_pose(name, required=True):
    db = poses_db()
    for nm in ([f'{name}_{a.tool}'] if a.tool else []) + [name]:
        pz = db.get(nm)
        if pz:
            if pz.get('arm', ARM) != ARM:
                sys.exit(f"'{nm}' 는 {pz.get('arm')} 팔 자세 (오른팔이어야 함)")
            v = pz['positions']
            return nm, np.array(v[:7], dtype=float), (float(v[7]) if len(v) > 7 else None)
    if required:
        sys.exit(f"'{name}' 가 {a.file} 에 없음 → pose_tuner 에서 sf {name}")
    return None, None, None


def ask(msg):
    if a.step and not a.dry_run:
        input(f'  {msg}  (Enter = 실행, Ctrl+C = 중단) ')


def rot(o):
    return np.array([[1 - 2 * (o.y ** 2 + o.z ** 2), 2 * (o.x * o.y - o.z * o.w), 2 * (o.x * o.z + o.y * o.w)],
                     [2 * (o.x * o.y + o.z * o.w), 1 - 2 * (o.x ** 2 + o.z ** 2), 2 * (o.y * o.z - o.x * o.w)],
                     [2 * (o.x * o.z - o.y * o.w), 2 * (o.y * o.z + o.x * o.w), 1 - 2 * (o.x ** 2 + o.y ** 2)]])


def pose_at(pos, ori):
    q = Pose()
    q.position.x, q.position.y, q.position.z = (float(v) for v in pos)
    q.orientation = ori
    return q


def pvec(ps):
    return np.array([ps.position.x, ps.position.y, ps.position.z])


def dur(t):
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


AX = {'x': 0, 'y': 1, 'z': 2}
BACK_SGN = -1.0 if a.back_axis.startswith('-') else 1.0
BACK_I = AX[a.back_axis.lstrip('+-')]
BACK_VEC = np.zeros(3)
BACK_VEC[BACK_I] = BACK_SGN


def backness(xyz):
    """'뒤로 간 정도' (m). 클수록 노트북 쪽."""
    return BACK_SGN * xyz[BACK_I]


class Arm(Node):
    def __init__(self):
        super().__init__('take_to_hang')
        self.fkc = self.create_client(GetPositionFK, '/compute_fk')
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.jtc = ActionClient(self, FollowJointTrajectory, f'/{ARM}_joint_trajectory_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, GripperCommand, f'/{ARM}_gripper_controller/gripper_cmd')
        self.q = {}
        self.links = [TCP]
        self.create_subscription(JointState, '/joint_states', lambda m: self.q.update(zip(m.name, m.position)), 10)

    def wait(self, fut, t=10.0):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=t)
        if not fut.done():
            raise RuntimeError('응답 시간 초과')
        return fut.result()

    def cur(self):
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
        t0 = time.time()
        while not all(j in self.q for j in JOINTS) and time.time() - t0 < 10:
            rclpy.spin_once(self, timeout_sec=0.1)
        return np.array([self.q[j] for j in JOINTS])

    def _fk(self, qv, links):
        r = GetPositionFK.Request()
        r.header.frame_id = a.base_frame
        r.fk_link_names = links
        r.robot_state.joint_state = JointState(name=JOINTS, position=[float(v) for v in qv])
        res = self.wait(self.fkc.call_async(r))
        if res.error_code.val != 1 or len(res.pose_stamped) != len(links):
            return None
        return [ps.pose for ps in res.pose_stamped]

    def setup_links(self, q0):
        ok = []
        for ln in [s for s in a.links.split(',') if s]:
            if self._fk(q0, [ln]) is not None:
                ok.append(ln)
        if TCP not in ok:
            ok.append(TCP)
        bad = [s for s in a.links.split(',') if s and s not in ok]
        self.links = ok
        print(f'[검사 링크] {", ".join(l.replace("openarm_right_", "") for l in ok)}'
              + (f'  (없어서 뺌: {", ".join(bad)})' if bad else ''))

    def fk(self, qv):
        r = self._fk(qv, [TCP])
        if r is None:
            raise RuntimeError('FK 실패')
        return r[0]

    def fk_links(self, qv):
        r = self._fk(qv, self.links)
        if r is None:
            raise RuntimeError('FK 실패 (검사 링크)')
        return {ln: pvec(ps) for ln, ps in zip(self.links, r)}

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
        jt = res.solution.joint_trajectory
        qs = []
        if jt.points:
            idx = [jt.joint_names.index(j) for j in JOINTS]
            qs = [np.array([pt.positions[i] for i in idx]) for pt in jt.points]
        return res.fraction, jt, qs

    def scaled(self, jt):
        for pt in jt.points:
            t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) / a.speed
            pt.time_from_start = dur(t)
            pt.velocities = [v * a.speed for v in pt.velocities]
            pt.accelerations = [v * a.speed * a.speed for v in pt.accelerations]
        jt.header.stamp.sec, jt.header.stamp.nanosec = 0, 0
        return jt

    def send(self, jt):
        g = FollowJointTrajectory.Goal()
        g.trajectory = jt
        gh = self.wait(self.jtc.send_goal_async(g))
        if not gh.accepted:
            raise RuntimeError('JTC 가 궤적을 거부 (오른팔 JTC 모드인지 확인)')
        res = self.wait(gh.get_result_async(), t=120.0)
        if res.result.error_code != 0:
            raise RuntimeError(f'궤적 실행 실패 error_code {res.result.error_code}')

    def joint_traj(self, q0, target):
        T = max(1.5, float(np.max(np.abs(target - q0))) / a.vel)
        jt = JointTrajectory(joint_names=JOINTS)
        n = 20
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)
            jt.points.append(JointTrajectoryPoint(positions=[float(v) for v in q0 + (target - q0) * s],
                                                  time_from_start=dur(T * k / n)))
        return jt, T

    def run_cart(self, waypoints, label):
        f, jt, _ = self.cartesian(self.cur(), waypoints)      # 실제 자세에서 다시 계획
        if f < a.min_frac:
            raise RuntimeError(f'{label}: 직선 경로 {f * 100:.0f}% 만 가능')
        print(f'  → {label} (직선 {f * 100:.0f}%)')
        self.send(self.scaled(jt))

    def run_joint(self, target, label):
        q0 = self.cur()
        jt, T = self.joint_traj(q0, target)
        print(f'  → {label}: 최대 {math.degrees(float(np.max(np.abs(target - q0)))):.1f}°, {T:.1f}s')
        self.send(jt)

    def gripper(self, v, label):
        g = GripperCommand.Goal()
        g.command.position = float(v)
        g.command.max_effort = a.grip_effort
        print(f'  → 그리퍼 {label} {v:.3f}')
        gh = self.wait(self.grip.send_goal_async(g))
        if gh.accepted:
            fut = gh.get_result_async()
            t0, last, still = time.time(), None, 0.0
            while not fut.done() and time.time() - t0 < 8.0:
                rclpy.spin_once(self, timeout_sec=0.05)
                v_now = self.q.get(FIN)
                still = still + 0.05 if (v_now is not None and last is not None and abs(v_now - last) < 2e-4) else 0.0
                last = v_now
                if time.time() - t0 > 1.0 and still > a.grip_still:
                    print(f'    손가락 멈춤 ({v_now:.4f}) → 잡은 것으로 봄')
                    break
        time.sleep(0.3)
        return self.q.get(FIN, float('nan'))

    def _grip_goal(self, v):
        g = GripperCommand.Goal()
        g.command.position = float(v)
        g.command.max_effort = a.grip_effort
        return self.grip.send_goal_async(g)

    def close_slow(self, target):
        """--close-s 동안 목표를 조금씩 줄여 천천히 닫음. 손가락이 공구에 막혀 멈추면 그 자리 - squeeze 로 유지."""
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.02)
        f0 = float(self.q.get(FIN, a.open))
        print(f'  → 그리퍼 천천히 닫기 {f0:.3f} → {target:.3f} ({a.close_s:.1f}s)')
        n = max(5, int(a.close_s / 0.1))
        hist = []
        for k in range(1, n + 1):
            cmd = f0 + (target - f0) * k / n
            self._grip_goal(cmd)
            t1 = time.time()
            while time.time() - t1 < a.close_s / n:
                rclpy.spin_once(self, timeout_sec=0.02)
            fv = self.q.get(FIN)
            hist.append(fv)
            # 명령은 계속 줄어드는데 손가락이 0.4 s 동안 안 움직이고, 명령보다 충분히 열려 있으면 = 공구에 막힘
            if (len(hist) >= 5 and fv is not None and None not in hist[-5:]
                    and max(hist[-5:]) - min(hist[-5:]) < 5e-4 and fv - cmd > 0.003):
                hold = max(target, fv - a.squeeze)
                print(f'    공구에 막힘 (손가락 {fv:.4f}) → {hold:.4f} 로 유지')
                self._grip_goal(hold)
                break
        t1 = time.time()
        while time.time() - t1 < 0.8:
            rclpy.spin_once(self, timeout_sec=0.05)
        fin = self.q.get(FIN, float('nan'))
        print(f'    그리퍼 실측 {fin:.4f}')
        return fin


def interp(q0, q1, n=16):
    return [q0 + (q1 - q0) * k / n for k in range(n + 1)]


def check_path(arm, qs, lim, label):
    """경로 위 점들의 검사 링크 위치. (통과?, 가장 뒤로 넘친 양 cm, 어느 링크, 최저 손끝 z)"""
    worst, worst_ln, zmin = -9.0, '', 9.0
    step = max(1, len(qs) // 24)
    for qv in qs[::step] + [qs[-1]]:
        pos = arm.fk_links(qv)
        for ln, xyz in pos.items():
            over = backness(xyz) - lim[ln]
            if over > worst:
                worst, worst_ln = over, ln
        zmin = min(zmin, pos[TCP][2])
    return worst <= 0, worst * 100, worst_ln.replace('openarm_right_', ''), zmin


def limits(arm, q_a, q_b):
    la, lb = arm.fk_links(q_a), arm.fk_links(q_b)
    lim = {}
    for ln in arm.links:
        v = max(backness(la[ln]), backness(lb[ln])) + a.back_tol_cm / 100
        if a.back_limit is not None:
            v = min(v, BACK_SGN * a.back_limit)
        lim[ln] = v
    return lim


def plan(arm, q_a, p_a, q_b, p_b, label, order, dip_cm=None):
    """q_a → q_b 후보 경로를 만들고 검사. (선택 이름, 단계 목록) — 단계: ('cart', waypoints) | ('joint', q)"""
    lim = limits(arm, q_a, q_b)
    up = pvec(p_a) + np.array([0, 0, a.lift_cm / 100])
    fwd = up - BACK_VEC * a.fwd_cm / 100
    above_b = pvec(p_b) + np.array([0, 0, max(0.0, up[2] - pvec(p_b)[2])])
    cands = {}
    for name in [s.strip() for s in order.split(',') if s.strip()]:
        try:
            if name == 'joint':
                qs, segs = interp(q_a, q_b), [('joint', q_b)]
            elif name in ('lift', 'fwd'):
                wp = [pose_at(up, p_a.orientation)] + ([pose_at(fwd, p_a.orientation)] if name == 'fwd' else [])
                f, _, qc = arm.cartesian(q_a, wp)
                if f < a.min_frac:
                    cands[name] = (False, f'직선 {f * 100:.0f}%', None)
                    continue
                qs, segs = qc + interp(qc[-1], q_b)[1:], [('cart', wp), ('joint', q_b)]
            elif name == 'high':
                # 들기(직선) → 접근점 바로 위 같은 높이 자세(접근 자세에서 위로 직선으로 구해 팔 모양이 같음)로 관절 이동 → 수직으로 내려감
                f1, _, qc1 = arm.cartesian(q_a, [pose_at(up, p_a.orientation)])
                if f1 < a.min_frac:
                    cands[name] = (False, f'들기 직선 {f1 * 100:.0f}%', None)
                    continue
                hp = pvec(p_b) + np.array([0, 0, max(0.0, up[2] - pvec(p_b)[2])])
                if hp[2] - pvec(p_b)[2] < 0.005:
                    qs, segs = qc1 + interp(qc1[-1], q_b)[1:], [('cart', [pose_at(up, p_a.orientation)]), ('joint', q_b)]
                else:
                    f2, _, qc2 = arm.cartesian(q_b, [pose_at(hp, p_b.orientation)])
                    if f2 < a.min_frac:
                        cands[name] = (False, f'접근점 위 직선 {f2 * 100:.0f}%', None)
                        continue
                    qh = qc2[-1]
                    qs = qc1 + interp(qc1[-1], qh)[1:] + qc2[::-1][1:]
                    segs = [('cart', [pose_at(up, p_a.orientation)]), ('joint', qh), ('cart', [pose_at(pvec(p_b), p_b.orientation)])]
            elif name == 'cart':
                wp = [pose_at(up, p_a.orientation), pose_at(above_b, p_b.orientation), pose_at(pvec(p_b), p_b.orientation)]
                f, _, qc = arm.cartesian(q_a, wp)
                if f < a.min_frac:
                    cands[name] = (False, f'직선 {f * 100:.0f}%', None)
                    continue
                fix = math.degrees(float(np.max(np.abs(qc[-1] - q_b))))
                if fix > a.cart_fix_deg:
                    cands[name] = (False, f'끝 관절이 목표와 {fix:.0f}° 다름 (팔 구성 다름)', None)
                    continue
                qs, segs = qc + interp(qc[-1], q_b, 8)[1:], [('cart', wp), ('joint', q_b)]
            else:
                print(f'  알 수 없는 후보 {name} (joint|lift|fwd|cart)')
                continue
        except RuntimeError as e:
            cands[name] = (False, str(e), None)
            continue
        ok, over, ln, zmin = check_path(arm, qs, lim, name)
        msg = f'뒤로 넘침 최대 {over:+.1f} cm ({ln}), 손끝 최저 z {zmin:.3f}'
        if dip_cm is not None:
            zlow = min(pvec(p_a)[2], pvec(p_b)[2]) - dip_cm / 100
            if zmin < zlow:
                ok, msg = False, msg + f' — 낮게 휨 (최저 {zmin:.3f} < {zlow:.3f})'
        cands[name] = (ok, msg, segs)
    print(f'[경로 {label}] 뒤 = {a.back_axis}, 허용 = 출발/도착보다 {a.back_tol_cm} cm'
          + (f', 절대 한계 {a.back_limit} m' if a.back_limit is not None else ''))
    chosen = None
    for name, (ok, msg, _) in cands.items():
        mark = 'OK ' if ok else 'X  '
        if ok and chosen is None:
            chosen, mark = name, '★  '
        print(f'  {mark}{name:5s} {msg}')
    if chosen is None:
        sys.exit(f'{label}: 뒤로 안 가는 경로가 없음 → --lift-cm/--fwd-cm 늘리거나 --order 로 시험, 또는 --back-axis 확인')
    print(f'  → {chosen} 경로 사용')
    return chosen, cands[chosen][2]


def run_plan(arm, segs, label):
    for kind, arg in segs:
        if kind == 'cart':
            arm.run_cart(arg, f'{label} 직선 구간')
        else:
            arm.run_joint(arg, label)


def main():
    nb, q_b, _ = find_pose(a.before)
    ns, q_s, _ = find_pose(a.start)
    close = a.close
    print(f'자세: 시작·끝={ns}, 잡기={nb}, 접근 {a.approach_dir} {a.approach_cm} cm 위에서')
    print(f'그리퍼 열기 {a.open:.3f} / 닫기 {close:.3f},  뒤 = 베이스 {a.back_axis}')

    if not a.dry_run:
        print('@@stage take 0.10', flush=True)          # task_runner 진행 표시
    if a.hang and not a.dry_run:
        start_hang_preload()
    if not a.dry_run:
        mode_sh = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'oa_mode.sh')
        if os.path.exists(mode_sh):
            st = subprocess.run(['bash', '-c', f'ros2 control list_controllers 2>/dev/null | grep -E "^{ARM}_joint_trajectory_controller"'],
                                capture_output=True, text=True).stdout
            if 'active' not in st.split():
                subprocess.run(['bash', mode_sh, ARM, 'jtc'])

    rclpy.init()
    arm = Arm()
    for c, name in ((arm.fkc, '/compute_fk'), (arm.cart, '/compute_cartesian_path')):
        if not c.wait_for_service(timeout_sec=5.0):
            sys.exit(f'{name} 없음 (MoveIt 실행 확인)')
    if not a.dry_run and not arm.jtc.wait_for_server(timeout_sec=5.0):
        sys.exit(f'/{ARM}_joint_trajectory_controller 없음 → ./oa_mode.sh {ARM} jtc')
    arm.setup_links(q_b)

    pb, ps = arm.fk(q_b), arm.fk(q_s)
    Rb = rot(pb.orientation)
    sh = np.array([a.grasp_dx, a.grasp_dy, a.grasp_dz]) / 100
    if np.linalg.norm(sh) > 1e-6:                        # 잡는 자리 미세 이동 (방향 유지, 저장 자세와 이어진 해)
        pg = pose_at(pvec(pb) + sh, pb.orientation)
        f, _, qc = arm.cartesian(q_b, [pg])
        if f < 0.99 or not qc:
            sys.exit(f'잡는 자리 이동 dx {a.grasp_dx} dy {a.grasp_dy} dz {a.grasp_dz} cm 직선 {f * 100:.0f}% → 값 줄이기')
        q_b, pb = qc[-1], pg
        print(f'[잡는 자리] {nb} 에서 dx {a.grasp_dx:+.1f} dy {a.grasp_dy:+.1f} dz {a.grasp_dz:+.1f} cm (방향 유지)')
    print(f'[hang 시작] 손끝 x={ps.position.x:+.3f} y={ps.position.y:+.3f} z={ps.position.z:+.3f}')
    print(f'[잡기]      손끝 x={pb.position.x:+.3f} y={pb.position.y:+.3f} z={pb.position.z:+.3f}')

    # ---- 접근점: before 로 들어가는 방향(기본 수직 아래)의 반대로 approach-cm, 손끝 방향은 before 그대로
    d = a.approach_dir.lstrip('+-')
    sgn = -1.0 if a.approach_dir.startswith('-') else 1.0
    if d == 'down':
        v = np.array([0.0, 0.0, -1.0])
    elif d.startswith('tcp_'):
        v = sgn * Rb[:, 'xyz'.index(d[-1])]
    else:
        v = np.zeros(3)
        v[AX[d]] = sgn
    v = v / np.linalg.norm(v)
    q_p = pp = None
    for cm in [a.approach_cm] + [c for c in (10.0, 8.0, 6.0, 4.0) if c < a.approach_cm]:
        pp_try = pose_at(pvec(pb) - v * cm / 100, pb.orientation)
        f, _, qc = arm.cartesian(q_b, [pp_try])          # before 에서 올라가는 직선 → 끝 관절값 = 접근점 (before 와 이어진 해)
        if f >= 0.99 and qc:
            q_p, pp = qc[-1], pp_try
            break
        print(f'  접근점 {cm:.1f} cm: 직선 {f * 100:.0f}% → 줄여서 다시')
    if q_p is None:
        sys.exit('접근점을 못 구함 → --approach-cm 줄이거나 --approach-dir tcp_z')
    dp = (pvec(pp) - pvec(pb)) * 100
    print(f'[접근점]    잡기 자세에서 dx {dp[0]:+.1f} dy {dp[1]:+.1f} dz {dp[2]:+.1f} cm '
          f'(관절 변화 최대 {math.degrees(float(np.max(np.abs(q_p - q_b)))):.1f}°)')

    go_name, go = plan(arm, q_s, ps, q_p, pp, f'{ns} → 접근점', a.go_order, dip_cm=a.go_dip_cm)
    back_name, back = plan(arm, q_p, pp, q_s, ps, f'접근점 → {ns}', a.order)

    if a.dry_run:
        print('dry-run: 여기까지 (팔 안 움직임)')
        return

    try:
        print(f'▶ 시나리오 시작: {go_name} → 내려가 잡기 → {back_name} 복귀 (Ctrl+C = 중단)')
        q0 = arm.cur()
        arm.gripper(a.open, '열기')
        if float(np.max(np.abs(q0 - q_s))) > math.radians(3):
            ok0, over0, ln0, _ = check_path(arm, interp(q0, q_s), limits(arm, q0, q_s), 'to_start')
            if not ok0:
                print(f'  경고: 지금 자세 → {ns} 관절 이동이 뒤로 {over0:.1f} cm 넘침 ({ln0})')
            ask(f'0) 지금 자세 → {ns}')
            arm.run_joint(q_s, ns)
        ask(f'1) {ns} → 접근점 ({go_name})')
        run_plan(arm, go, '접근점')
        ask(f'2) 잡는 자리까지 내려가기 ({np.linalg.norm(dp):.0f} cm 직선)')
        arm.run_cart([pb], '잡는 자리로 내려가기')
        ask('3) 그리퍼 닫기 (공구 잡기)')
        fin = arm.close_slow(close)
        if fin > a.open - 0.003:
            print(f'  손가락 {fin:.4f} — 거의 안 닫힘 (공구를 못 잡았을 수 있음)')
        ask('4) 공구 든 채 접근점으로 올라오기')
        arm.run_cart([pp], '올라오기')
        ask(f'5) 접근점 → {ns} ({back_name})')
        run_plan(arm, back, ns)
        e = math.degrees(float(np.max(np.abs(arm.cur() - q_s))))
        print(f'■ 도착: {ns} 와 관절 최대 {e:.1f}° 차이, 손가락 {arm.q.get(FIN, float("nan")):.4f}')
        held = fin <= a.open - 0.003
    except KeyboardInterrupt:
        print('\n중단 — 팔은 마지막 목표에서 JTC 로 멈춰 있음')
    except RuntimeError as e:
        print(f'\n에러: {e}')
    finally:
        arm.destroy_node()
        rclpy.try_shutdown()
    if a.hang:
        run_hang(locals().get('held', False))


HANG = {}


def start_hang_preload():
    """시작하자마자 hang_demo 를 띄워 걸기 ACT 모델을 미리 로딩 (팔은 안 건드리고 신호 파일을 기다림)."""
    ws = os.path.dirname(os.path.abspath(__file__))
    flag = f'/tmp/take_to_hang_go_{os.getpid()}'
    if os.path.exists(flag):
        os.remove(flag)
    cmd = ['python3', os.path.join(ws, 'hang_demo.py'), '--holding', '--auto',
           '--wait-file', flag, '--wait-pid', str(os.getpid())]
    if a.tool:
        cmd += ['--tool', a.tool]
    if a.hang_model and os.path.isdir(os.path.join(ws, os.path.expanduser(a.hang_model))):
        cmd += ['--model', a.hang_model]
    elif a.hang_model:
        print(f'  (걸기 모델 {a.hang_model} 없음 → hang_demo 기본 모델)')
    cmd += a.hang_args.split()
    print(f'▶ 걸기 ACT 미리 로딩: {" ".join(cmd[1:])}')
    HANG['proc'] = subprocess.Popen(cmd, cwd=ws)
    HANG['flag'] = flag


def run_hang(held):
    proc, flag = HANG.get('proc'), HANG.get('flag')
    if proc is None:
        return
    with open(flag + '.tmp', 'w') as fh:
        fh.write('go' if held else 'abort')
    os.replace(flag + '.tmp', flag)                   # 한 번에 생기게 (반쯤 쓴 파일을 읽지 않게)
    if not held:
        print('걸기 ACT 안 함: 공구를 쥔 채 hang_start 에 도착하지 못함')
    else:
        print('\n▶ 걸기 ACT 시작 신호 보냄 (그리퍼는 쥔 채, 걸 때 policy 가 엶)')
        print('@@stage at_hang_start 0.50', flush=True)
    try:
        rc = proc.wait()
    except KeyboardInterrupt:
        rc = proc.wait()
    finally:
        if os.path.exists(flag):
            os.remove(flag)
    sys.exit(rc if held else 1)


if __name__ == '__main__':
    main()
