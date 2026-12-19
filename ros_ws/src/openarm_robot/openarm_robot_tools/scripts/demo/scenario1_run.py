#!/usr/bin/env python3
"""시나리오 1 한 번: 왼팔 ACT 집기 ∥ 오른팔 트레이 잡기 → 트레이에 공구 놓기.

  python3 scenario1_run.py hammer                 # 공구 id (driver → screwdriver 모델)
  python3 scenario1_run.py axe --tray-args "--grasp-dy -1.5"   # 트레이 데모 옵션 그대로 넘기기
  python3 scenario1_run.py hammer --no-return     # 놓은 뒤 왼팔 left_start 복귀 안 함

흐름 (단계별 Enter 없음):
  0. 왼팔 forward
  1. 동시에:  왼팔 = policy_node/run (ACT 집기 → 빼기 자세에서 자동 정지)
              오른팔 = tray_grasp_demo.py --yes (대기점 → 준비 자세 → 집기 → 10 cm 빼기 → right_receive, 중력 보상)
     왼팔이 먼저 끝나면 그 자리에서 대기, 트레이가 right_receive 에 도착할 때까지 기다림
  2. (선택, 기본 끔) 오른팔 트레이 이동 --right-dy-cm / --right-down-max  ※ 12-17 오프라인 계산: right_receive 는 J7 이
     한계(±90°)에서 6° 밖에 안 남아서 -y 5 cm·아래 이동은 J7 한계에 걸림 → 대신 왼팔 놓는 점을 옮김
     왼팔: left_handover_<모델> 손끝에서 왼쪽(+y) --drop-dy-cm(기본 3) · 위 --drop-up-cm(기본 3) cm,
     손목은 --drop-vertical(기본 0.3) 만큼 세움 (hammer: 수직에서 69° → 48°). 1.0(완전 수직)은 어깨 J2 를 -168° 까지
     돌리는 위험한 해만 나와서 쓰지 말 것. 저장 자세에서 --max-jump-deg(40°) 넘게 바뀌는 IK 해는 버림
  안전: 왼팔·오른팔 모든 이동 전에 (a) 관절 한계에서 --limit-margin-deg(기본 8°) 안쪽인지 (URDF 한계),
        (b) 지금→목표 관절 경로 12점을 MoveIt 충돌 검사(양팔·몸통, 지금 장면 기준) 해서 하나라도 걸리면 안 움직이고 멈춤.
        IK 도 충돌 피하는 해만 받음.
  3. 왼팔 그리퍼 크게 열어 트레이에 떨어뜨림 → 같은 방향 그대로 --exit-up-cm(기본 5 cm) 위로 뺌
     (--drop-vertical 0 이면 예전처럼 left_release_exit_<모델>)
  3b. 오른팔 트레이 흔들기: 좌우(y)·앞뒤(x) ±--jiggle-cm(기본 0.7 cm) 를 --jiggle-n 번 → 공구가 트레이 홈에 자리잡게
      (트레이 데모가 남긴 처짐 보상값을 그대로 유지한 채 흔듦)
  4. 왼팔: 바깥쪽(--left-out-dir, 기본 베이스 +y)으로 --left-out-cm(기본 12 cm) 크게 비켜난 뒤 left_start 로 복귀
     (오른팔·트레이 쪽으로 쓸고 내려가지 않게). 오른팔은 트레이 든 채 right_receive 에서 멈춤

전제: devices(bringup+MoveIt), arm_node, policy_node 실행 중. mission_node 는 켜 있어도 되지만 goal 은 보내지 말 것.
이 스크립트와 tray_grasp_demo.py 는 같은 폴더. 시스템 파이썬 (venv 끔).
어느 쪽이든 실패하면 다음 단계로 안 가고 멈춤. Ctrl+C 하면 정책 goal 취소 + 트레이 데모 종료.
"""
import argparse
import os
import shlex
import subprocess
import sys
import threading
import time

import math

import numpy as np
import yaml
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK, GetStateValidity
from rcl_interfaces.srv import GetParameters, SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
import xml.etree.ElementTree as ET
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_robot_interfaces.action import ArmMove, PolicyRun

p = argparse.ArgumentParser()
p.add_argument('tool')
p.add_argument('--ckpt', default='last')
p.add_argument('--policy-timeout', type=float, default=30.0, help='[12-19 60 → 30] 왼팔 ACT 최대 시간 (s)')
p.add_argument('--grip-ok-min', type=float, default=0.001, help='ACT 가 실패로 끝나도 finger 가 이 사이면 잡은 걸로 보고 계속')
p.add_argument('--grip-ok-max', type=float, default=0.015)
p.add_argument('--tray-level-ref', default='right_grap', help='이 저장 자세(트레이가 책상 위)의 손끝 방향을 수평 기준으로')
p.add_argument('--cart-step-deg', type=float, default=4.0, help='수평 경로 점 간격 (관절 최대 변화 °)')
p.add_argument('--cart-dx', type=float, default=None, help='cart_above 최종 손끝 베이스 x 이동 (cm, 수평 유지)')
p.add_argument('--cart-dy', type=float, default=None)
p.add_argument('--cart-yaw', default=None, help="cart_above 그리퍼 수평 방향 (°, 베이스: -90=바깥 오른쪽, 0=앞). 'free' = 자유. 'saved' = 저장 자세 방향 그대로(수평만). 작을수록(더 -) 위에서 볼 때 시계 방향. 기본: right_cart_omx 면 saved, right_cart_above 면 -60")
p.add_argument('--cart-j3', type=int, default=1, help='1 = 목표 자세 해가 여러 개면 J3(외회전) 가장 작은 쪽')
p.add_argument('--cart-dz', type=float, default=None)
p.add_argument('--cart-approach-cm', type=float, default=8.0, help='마지막 구간: 목표보다 이만큼 +y(몸 쪽) 점에서 -y(오른쪽)로 직선 접근 (0 = 안 씀) [사용자 12-18: 뒤(-x)에서 들어가지 말 것]')
p.add_argument('--cart-approach-up', type=float, default=0.0, help='접근 시작점 높이 (cm, 목표 대비)')
p.add_argument('--cart-pull-cm', type=float, default=8.0, help='가는 길 가운데 경유점을 직선보다 몸 쪽(-x)으로 (트레이 거치대 피하기, 0 = 경유점 없음)')
p.add_argument('--cart-lift-cm', type=float, default=3.0, help='경유점을 이만큼 위로')
p.add_argument('--cart-tray', action='store_true', help='--cart-only 와 같이: 먼저 tray_grasp_demo 로 트레이 집어 right_receive → 카트로')
p.add_argument('--cart-here', action='store_true', help='--cart-only 와 같이: receive 로 안 가고 지금 자리에서 바로 목표로 (경유점 없음, 트레이 수평)')
p.add_argument('--cart-only', action='store_true', help='데모: 오른팔 right_receive → cart_above 수평 이동만 (왼팔·정책·트레이 집기 없음)')
p.add_argument('--cart-cycles', type=int, default=1, help='--cart-only 반복 횟수 (above 에서 Enter → 수평 유지로 receive 복귀 → 다시)')
p.add_argument('--cart-grip', type=float, default=0.0, help='--cart-only 시작 때 그리퍼 열고 Enter 후 이 값으로 닫기 (0 = 그리퍼 안 건드림, 트레이면 0.014)')
p.add_argument('--cart-exit', default='tray', help="--cart-only 끝: 카트 도착 후 Enter → 'tray' = right_receive 거쳐 트레이 거치대에 놓고 그리퍼 열고 standby (기본). 자세 이름 = 그 자세로 빼기(트레이 쥔 채). '' = 안 뺌")
p.add_argument('--tray-home-tol-deg', type=float, default=20.0, help='--tray-home 시작 때 지금 자세가 --cart 저장 자세에서 이 각도 안이어야 함')
p.add_argument('--tray-home', action='store_true', help='main 명령 tray_home: --cart-only 와 같이, 지금 자리(카트 자세)에서 바로 빼서 트레이 거치대에 놓고 standby (Enter 없음)')
p.add_argument('--cart-exit-cm', type=float, default=8.0, help='빼기 첫 구간: 카트 자세에서 몸 쪽(+y) 직선 거리 (들어온 길 반대, 0 = 안 씀)')
p.add_argument('--cart-exit-up-cm', type=float, default=0.0, help='빼기 직선 끝 높이 (cm)')
p.add_argument('--cart-exit-level', type=int, default=0, help='1 = 빼기 2구간도 트레이 수평 유지 시도 (안 되면 관절 보간). 기본 0: 빈 트레이라 관절 보간')
p.add_argument('--rack-direct', type=int, default=1, help='[12-19 기본 1] 1 = tray_home 에서 +y 직선 빼기 뒤 right_receive 를 안 거치고 바로 트레이 거치대로 (tray_grasp_demo --place-only). 직선 빼기가 안 되면 예전 길(right_receive 경유)')
p.add_argument('--cart-margin-deg', type=float, default=5.0, help='트레이 이동 경로만 관절 한계 여유 (°, 다른 이동은 --limit-margin-deg)')
p.add_argument('--left-with-cart', type=int, default=1, help='1 = 왼팔 복귀를 오른팔 트레이 이동과 동시에 (두 팔 같이 안전 검사)')
p.add_argument('--left-delay', type=float, default=0.5, help='동시 이동 때 왼팔 출발 지연 (s)')
p.add_argument('--early-stop', type=int, default=1, help='1 = 트레이 준비 + 왼팔이 잡고 끝 자세 근처면 ACT 일찍 끝냄')
p.add_argument('--early-end-deg', type=float, default=20.0, help='early-stop: left_pick_end_<공구> 까지 관절 최대 차')
p.add_argument('--early-grip-s', type=float, default=2.0, help='early-stop: 잡은 상태 유지 시간')
p.add_argument('--early-back-cm', type=float, default=6.0, help='early-stop (끝 자세 없이): 잡은 자리에서 손끝이 이만큼 뒤(-x)로 빠지고')
p.add_argument('--early-still-s', type=float, default=1.5, help='  그 뒤 이 시간 동안 관절 변화 --early-still-deg 안이면 끝 (공구마다 끝 자세가 달라도 됨)')
p.add_argument('--early-still-deg', type=float, default=1.5)
p.add_argument('--pose-tool', default='hammer', help="왼팔 공구별 자세(left_handover_ · left_release_exit_ · left_pick_end_<공구>)를 이 공구 것으로 통일. '' = 공구마다 자기 자세 [12-19]")
p.add_argument('--tray-args', default='', help='tray_grasp_demo.py 에 더 넘길 옵션 (따옴표로)')
p.add_argument('--tray-timeout', type=float, default=120.0)
p.add_argument('--release-open', type=float, default=0.04)
p.add_argument('--release-wait', type=float, default=0.5)
p.add_argument('--exit-vel', type=float, default=0.3)
p.add_argument('--no-return', action='store_true')
p.add_argument('--drop-up-cm', type=float, default=3.0, help='left_handover 손끝보다 이만큼 위에서 놓기')
p.add_argument('--drop-dx-cm', type=float, default=-1.5, help='놓는 점 베이스 x 이동 (- = 몸 쪽) [12-19: -2.5 → -1.5]')
p.add_argument('--drop-dy-cm', type=float, default=3.0, help='놓는 점 베이스 y 이동 (+ = 왼쪽, 트레이 쪽으로)')
p.add_argument('--max-jump-deg', type=float, default=40.0, help='놓는 자세가 저장 자세에서 이보다 많이 바뀌면 거부 (이상한 팔 구성 방지)')
p.add_argument('--drop-vertical', type=float, default=0.3, help='놓을 때 손목 세우기 0~1 (1 = 손끝이 수직 아래)')
p.add_argument('--drop-tilt-deg', type=float, default=0.0, help='놓을 때 손목을 베이스 y 축 둘레로 틀어 공구가 -x 쪽으로 내려가게 (°, 안 되면 2/3·1/3·0 으로)')
p.add_argument('--drop-axis', default='z', help='손끝 접근축 (tcp x/y/z) — 이 축을 아래로 향하게')
p.add_argument('--exit-up-cm', type=float, default=5.0, help='놓은 뒤 위로 뺄 거리')
p.add_argument('--right-dy-cm', type=float, default=0.0, help='놓기 전 오른팔 트레이 베이스 y 이동 (cm, - = 로봇 오른쪽)')
p.add_argument('--right-down-max', type=float, default=0.0, help='오른팔 트레이를 최대 이만큼까지 내려 봄 (cm, 0 = 안 내림)')
p.add_argument('--limit-margin-deg', type=float, default=8.0, help='관절 한계에서 이만큼 안쪽만 허용')
p.add_argument('--ee-dx-cm', type=float, default=1.5, help='왼팔 ACT 마지막 잡기 손끝 +x 보정 (cm). 주면 policy_node 파라미터를 이 값으로 설정 (0 = 끔)')
p.add_argument('--check-only', action='store_true', help='팔 안 움직이고 계산·안전 검사만 (정책·트레이도 안 돌림, 지금 자세 기준)')
p.add_argument('--jiggle-cm', type=float, default=0.0, help='오른팔 트레이 흔들기 크기 (0 = 안 흔듦)')
p.add_argument('--jiggle-n', type=int, default=3, help='축마다 왕복 횟수')
p.add_argument('--jiggle-mode', default='rot', help='rot = 베이스 축 기준으로 트레이를 기울였다 폈다 (기본), move = 수평 이동')
p.add_argument('--jiggle-deg', type=float, default=8.0, help='rot 모드 기울이는 각도 (°)')
p.add_argument('--jiggle-rot-axis', default='tz', help='rot 모드 회전축: tz = 그리퍼 축(트레이 좌우 까딱, 기본), x/y = 베이스 축 '
               '(right_receive 에선 y 축은 J7 한계로 한쪽이 안 됨)')
p.add_argument('--jiggle-axes', default='y', help='흔들 축 순서 (베이스 x/y)')
p.add_argument('--jiggle-t', type=float, default=0.15, help='한 번 움직이는 시간 s')
p.add_argument('--left-out-cm', type=float, default=12.0, help='왼팔 복귀 전 바깥으로 비켜날 거리 (0 = 바로 복귀)')
p.add_argument('--left-out-dir', default='+y', help='바깥 방향 (베이스 축 +y/-y/+x/-x)')
p.add_argument('--left-out-up-cm', type=float, default=3.0, help='비켜날 때 같이 올릴 높이')
p.add_argument('--base-frame', default='openarm_body_link0')
p.add_argument('--cart', default='right_cart_omx', help='공구 받은 뒤 오른팔이 트레이 들고 갈 자세 (빈 문자열 = 안 감)')
p.add_argument('--cart-vel', type=float, default=0.25, help='트레이 옮길 때 관절 평균 속도 rad/s (느릴수록 안 흘림)')
p.add_argument('--cart-n', type=int, default=12, help='수평 유지 경로 구간당 최소 점 개수')
p.add_argument('--cart-exact', action='store_true', help='마지막에 저장 자세 관절값 그대로 (기본: 같은 위치, 트레이 수평)')
a = p.parse_args()
if a.tray_home:
    a.cart_only = True
TOOL_MODELS = {'driver': 'screwdriver', 'drill': 'power_drill'}
MODEL = TOOL_MODELS.get(a.tool, a.tool)
HERE = os.path.dirname(os.path.abspath(__file__))


def q2R(o):
    return np.array([[1 - 2 * (o.y ** 2 + o.z ** 2), 2 * (o.x * o.y - o.z * o.w), 2 * (o.x * o.z + o.y * o.w)],
                     [2 * (o.x * o.y + o.z * o.w), 1 - 2 * (o.x ** 2 + o.z ** 2), 2 * (o.y * o.z - o.x * o.w)],
                     [2 * (o.x * o.z - o.y * o.w), 2 * (o.y * o.z + o.x * o.w), 1 - 2 * (o.x ** 2 + o.y ** 2)]])


def R2q(R):
    from geometry_msgs.msg import Quaternion
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * S, (R[2, 1] - R[1, 2]) / S, (R[0, 2] - R[2, 0]) / S, (R[1, 0] - R[0, 1]) / S
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / S, 0.25 * S, (R[0, 1] + R[1, 0]) / S, (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / S, (R[0, 1] + R[1, 0]) / S, 0.25 * S, (R[1, 2] + R[2, 1]) / S
    else:
        S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / S, (R[0, 2] + R[2, 0]) / S, (R[1, 2] + R[2, 1]) / S, 0.25 * S
    return Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)



# ---- LEVEL-KIN BEGIN: URDF 체인 FK + 수치 야코비안 (MoveIt IK 의 해 튐 없이, 관절 보간 점에서 최소 수정)
def _rpy(r, p_, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p_), math.sin(p_), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axang(ax, t):
    ax = np.asarray(ax, float) / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def _rotvec(Rm):
    c = max(-1.0, min(1.0, (np.trace(Rm) - 1) / 2))
    th = math.acos(c)
    if th < 1e-9:
        return np.zeros(3)
    v = np.array([Rm[2, 1] - Rm[1, 2], Rm[0, 2] - Rm[2, 0], Rm[1, 0] - Rm[0, 1]])
    return v * th / (2 * math.sin(th)) if th < math.pi - 1e-6 else v


def _level(Rm, up):
    """Rm 을 최소로 돌려서 손끝 좌표 벡터 up 이 베이스 +z 를 향하게"""
    w = Rm @ up
    ax = np.cross(w, [0.0, 0.0, 1.0])
    sn = np.linalg.norm(ax)
    return _axang(ax, math.atan2(sn, w[2])) @ Rm if sn > 1e-9 else Rm


class Chain:
    def __init__(self, urdf, base, tip, joints):
        root = ET.fromstring(urdf)
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        ch, link = [], tip
        while link != base:
            j = by_child.get(link)
            if j is None:
                raise RuntimeError(f'URDF 에서 {base} → {tip} 체인 없음')
            ch.append(j)
            link = j.find('parent').get('link')
        self.j = []
        for j in reversed(ch):
            o = j.find('origin')
            xyz = np.array([float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()])
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            ax = j.find('axis')
            axv = np.array([float(v) for v in ax.get('xyz').split()]) if ax is not None else np.array([0, 0, 1.0])
            self.j.append((j.get('name'), j.get('type'), xyz, _rpy(*rpy), axv))
        self.names = joints
        lim = {j.get('name'): j.find('limit') for j in root.findall('joint')}
        self.lo = np.array([float(lim[n].get('lower')) if lim.get(n) is not None else -3.0 for n in joints])
        self.hi = np.array([float(lim[n].get('upper')) if lim.get(n) is not None else 3.0 for n in joints])

    def fk(self, qv):
        q = dict(zip(self.names, qv))
        Rm, t = np.eye(3), np.zeros(3)
        for name, typ, xyz, Ro, ax in self.j:
            t = t + Rm @ xyz
            Rm = Rm @ Ro
            if typ in ('revolute', 'continuous'):
                Rm = Rm @ _axang(ax, q.get(name, 0.0))
        return Rm, t

    def jac(self, qv, eps=1e-6):
        R0, t0 = self.fk(qv)
        J = np.zeros((6, 7))
        for i in range(7):
            q2 = np.array(qv, float)
            q2[i] += eps
            R1, t1 = self.fk(q2)
            J[:3, i] = (t1 - t0) / eps
            J[3:, i] = _rotvec(R1 @ R0.T) / eps
        return R0, t0, J

    def solve(self, q0, Rt, pt, pref=None, margin_deg=12.0, it=300, up=None):
        """손끝을 (Rt, pt) 로. up(손끝 좌표 벡터) 을 주면 방향은 'up 이 수직' 만 맞추고 수직축 둘레 돌림(yaw)은 자유.
        남는 자유도는 pref(없으면 q0) 쪽으로 — pref 는 한계에서 margin 안쪽으로 당겨 둠.
        null-space 항이 '목표 자세로 당기기' 라서 반복해도 쌓이지 않음 (예전: 한계 밀어내기가 반복마다 누적 → 해 튐)."""
        q = np.array(q0, float)
        m = math.radians(margin_deg)
        qp = np.clip(np.array(q0 if pref is None else pref, float), self.lo + m, self.hi - m)
        n_t = 6 if up is None else (2 if pt is None else 5)
        for i in range(it):
            Rc, tc, J = self.jac(q)
            if up is None:
                e = np.concatenate([pt - tc, _rotvec(Rt @ Rc.T)])
            elif pt is None:                       # 수평만 (위치는 pref 를 따라감)
                e = _rotvec(_level(Rc, up) @ Rc.T)[:2]
                J = J[3:5]
            else:
                r = _rotvec(_level(Rc, up) @ Rc.T)
                e = np.concatenate([pt - tc, r[:2]])
                J = J[:5]
            # 한계 가까운 관절은 무겁게 (가중 의사역행렬) → 다른 관절로 자세를 맞춤
            d = np.minimum(q - self.lo, self.hi - q)
            near = m + math.radians(10)
            Wi = 1.0 / (1.0 + 50.0 * np.clip((near - d) / near, 0, None) ** 2)
            JW = J * Wi
            Jp = JW.T @ np.linalg.inv(JW @ J.T + 1e-6 * np.eye(n_t))
            dn = (np.eye(7) - Jp @ J) @ (0.3 * (qp - q))
            ep, er = (np.zeros(3), e) if pt is None else (e[:3], e[3:])
            if np.linalg.norm(ep) < 1e-5 and np.linalg.norm(er) < 1e-4 and np.max(np.abs(dn)) < 1e-4:
                return q, True
            dq = Jp @ e + dn
            s = float(np.max(np.abs(dq)))
            q = q + (dq * (0.2 / s) if s > 0.2 else dq)
        Rc, tc = self.fk(q)
        er = _rotvec(Rt @ Rc.T) if up is None else _rotvec(_level(Rc, up) @ Rc.T)
        ok = (pt is None or np.linalg.norm(pt - tc) < 1e-4) and np.linalg.norm(er) < 1e-3
        return q, ok


def level_path(chain, q0, qg, up, step_deg=4.0, n_min=12):
    """q0 → qg. 트레이 up(손끝 좌표 벡터)을 계속 수직으로. 1차: 수평만 맞추고 나머지는 관절 보간(v) 쪽.
    2차: 1차 경로의 손끝 위치에 '끝 위치 차이'를 smoothstep 으로 나눠 더해 목표 위치에 정확히 도착 (yaw 는 저장 자세 쪽).
    점 수는 관절 변화 최대 / step_deg 이상."""
    N = max(n_min, int(math.ceil(math.degrees(float(np.max(np.abs(qg - q0)))) / step_deg)))
    p1, prev = [], np.array(q0, float)
    for k in range(1, N + 1):
        v = q0 + (qg - q0) * k / N
        q, ok = chain.solve(prev + (qg - q0) / N, None, None, pref=v, up=up)
        if not ok:
            raise RuntimeError(f'수평 경로 {k}/{N} 계산 실패')
        p1.append(q)
        prev = q
    dp = chain.fk(qg)[1] - chain.fk(p1[-1])[1]
    pts, prev = [], np.array(q0, float)
    for k in range(1, N + 1):
        u = k / N
        u = u * u * (3 - 2 * u)
        pt = chain.fk(p1[k - 1])[1] + dp * u
        q, ok = chain.solve(prev + (p1[k - 1] - (p1[k - 2] if k > 1 else q0)), None, pt, pref=p1[k - 1] + (qg - p1[-1]) * u, up=up)
        if not ok:
            raise RuntimeError(f'수평 경로 {k}/{N} 계산 실패 (위치 맞춤)')
        pts.append(q)
        prev = q
    return pts, N


def line_path(chain, q0, R0, p0, R1, p1, N, pref=None):
    """손끝 직선 (p0→p1), 방향 R0→R1 구면 보간. 남는 자유도는 pref(없으면 q0) 쪽."""
    pts, prev = [], np.array(q0, float)
    rv = _rotvec(R1 @ R0.T)
    th = float(np.linalg.norm(rv))
    for k in range(1, N + 1):
        u = k / N
        Rt = (_axang(rv, th * u) if th > 1e-9 else np.eye(3)) @ R0
        q, ok = chain.solve(prev, Rt, p0 + (p1 - p0) * u, pref=q0 if pref is None else pref)
        if not ok:
            raise RuntimeError(f'직선 경로 {k}/{N} 계산 실패')
        pts.append(q)
        prev = q
    return pts
# ---- LEVEL-KIN END

class Run(Node):
    def __init__(self):
        super().__init__('scenario1_run')
        self.arm = ActionClient(self, ArmMove, 'arm_node/move')
        self.pol = ActionClient(self, PolicyRun, 'policy_node/run')
        self.fk = self.create_client(GetPositionFK, '/compute_fk')
        self.ikc = self.create_client(GetPositionIK, '/compute_ik')
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.valid = self.create_client(GetStateValidity, '/check_state_validity')
        self.limits = None
        self.jtc = {s: ActionClient(self, FollowJointTrajectory, f'/{s}_joint_trajectory_controller/follow_joint_trajectory')
                    for s in ('left', 'right')}
        self.q = {}
        self.ref = {}
        self.create_subscription(JointState, '/joint_states', lambda m: self.q.update(zip(m.name, m.position)), 10)
        for s in ('left', 'right'):
            self.create_subscription(JointTrajectoryControllerState, f'/{s}_joint_trajectory_controller/controller_state',
                                     lambda m, s=s: self.ref.__setitem__(s, dict(zip(m.joint_names, m.reference.positions))), 10)

    # --- MoveIt / JTC 직접 (arm_node 에 없는 동작용)
    @staticmethod
    def J(side):
        return [f'openarm_{side}_joint{i}' for i in range(1, 8)]

    def cur(self, side):
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.03)
        t0 = time.time()
        while not all(j in self.q for j in self.J(side)):     # 처음엔 /joint_states 발견이 늦을 수 있음 (최대 10s)
            if time.time() - t0 > 10.0:
                raise RuntimeError(f'/joint_states 에 {side} 팔 관절이 10s 동안 안 들어옴 (bringup 확인)')
            rclpy.spin_once(self, timeout_sec=0.1)
        return np.array([self.q[j] for j in self.J(side)])

    def fk_pose(self, side, qv):
        r = GetPositionFK.Request()
        r.header.frame_id = a.base_frame
        r.fk_link_names = [f'openarm_{side}_hand_tcp']
        r.robot_state.joint_state = JointState(name=self.J(side), position=[float(v) for v in qv])
        res = self.wait(self.fk.call_async(r), 5.0)
        if res.error_code.val != 1:
            raise RuntimeError('FK 실패')
        return res.pose_stamped[0].pose

    def ik(self, side, pose, seed):
        r = GetPositionIK.Request()
        r.ik_request.group_name = f'{side}_arm'
        r.ik_request.ik_link_name = f'openarm_{side}_hand_tcp'
        r.ik_request.pose_stamped.header.frame_id = a.base_frame
        r.ik_request.pose_stamped.pose = pose
        r.ik_request.robot_state.joint_state = JointState(name=self.J(side), position=[float(v) for v in seed])
        r.ik_request.robot_state.is_diff = True       # 나머지(반대 팔 등)는 지금 장면 값
        r.ik_request.avoid_collisions = True
        r.ik_request.timeout = Duration(sec=0, nanosec=500_000_000)
        res = self.wait(self.ikc.call_async(r), 5.0)
        if res.error_code.val != 1:
            raise RuntimeError(f'IK 실패 (code {res.error_code.val})')
        d = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return np.array([d[j] for j in self.J(side)])

    # --- 안전 검사
    def load_limits(self):
        if self.limits is not None:
            return self.limits
        self.limits = {}
        for node in ('/robot_state_publisher', '/move_group'):
            cli = self.create_client(GetParameters, f'{node}/get_parameters')
            if not cli.wait_for_service(timeout_sec=2.0):
                continue
            req = GetParameters.Request(names=['robot_description'])
            res = self.wait(cli.call_async(req), 5.0)
            if res.values and res.values[0].string_value:
                self.urdf = res.values[0].string_value
                root = ET.fromstring(res.values[0].string_value)
                for j in root.findall('joint'):
                    lim = j.find('limit')
                    if lim is not None and j.get('type') in ('revolute', 'prismatic'):
                        self.limits[j.get('name')] = (float(lim.get('lower', '-1e9')), float(lim.get('upper', '1e9')))
                break
        if not self.limits:
            log('  경고: URDF 관절 한계를 못 읽음 → 한계 검사 없이 충돌 검사만')
        return self.limits

    def check(self, side, q, what, start=None):
        m = math.radians(a.limit_margin_deg)
        for i, (j, v) in enumerate(zip(self.J(side), q)):
            lo, hi = self.load_limits().get(j, (-1e9, 1e9))
            mj = m
            if start is not None:   # 이미 여유 안쪽에서 출발했으면, 그보다 한계 쪽으로 더 가지만 않으면 허용
                mj = min(m, min(start[i] - lo, hi - start[i]) - math.radians(0.5))
            if v < lo + mj or v > hi - mj:
                raise RuntimeError(f'안전: {what} — {j} {math.degrees(v):.1f}° 가 한계 [{math.degrees(lo):.0f}, {math.degrees(hi):.0f}]° '
                                   f'에서 {a.limit_margin_deg:.0f}° 안쪽이 아님')
        r = GetStateValidity.Request()
        r.robot_state.joint_state = JointState(name=self.J(side), position=[float(v) for v in q])
        r.robot_state.is_diff = True
        r.group_name = f'{side}_arm'
        res = self.wait(self.valid.call_async(r), 5.0)
        if not res.valid:
            c = ', '.join(sorted({f'{x.contact_body_1}↔{x.contact_body_2}' for x in res.contacts})[:4])
            raise RuntimeError(f'안전: {what} — 충돌 ({c or "이유 미상"})')

    def check_path(self, side, q_to, what, n=12):
        q0 = self.cur(side)
        for k in range(1, n + 1):
            self.check(side, q0 + (q_to - q0) * k / n, f'{what} 경로 {k}/{n}', start=q0 if k < n else None)

    def send_traj(self, side, names, pts, t_end):
        jt = JointTrajectory(joint_names=names)
        n = len(pts)
        for k, q in enumerate(pts, start=1):
            t = t_end[k - 1] if isinstance(t_end, list) else t_end * k / n
            jt.points.append(JointTrajectoryPoint(positions=[float(v) for v in q],
                                                  time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        g = FollowJointTrajectory.Goal()
        g.trajectory = jt
        gh = self.wait(self.jtc[side].send_goal_async(g), 5.0)
        if not gh.accepted:
            raise RuntimeError(f'{side} JTC 거부 (JTC 모드인지)')
        res = self.wait(gh.get_result_async(), 60.0)
        if res.result.error_code != 0:
            raise RuntimeError(f'{side} 궤적 실패 {res.result.error_code}')

    def joint_to(self, side, target, vel=0.3, what='이동'):
        self.check_path(side, target, what)
        if a.check_only:
            log(f'  [check-only] {what} 안전 OK (안 움직임)')
            return
        q0 = self.cur(side)
        T = max(1.5, float(np.max(np.abs(target - q0))) / vel)
        pts, ts = [], []
        for k in range(1, 21):
            u = k / 20
            u = u * u * (3 - 2 * u)
            pts.append(q0 + (target - q0) * u)
            ts.append(T * k / 20)
        self.send_traj(side, self.J(side), pts, ts)

    def hold_offset(self, side):
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
        fb = self.cur(side)
        ref = self.ref.get(side)
        return fb, (np.array([ref[j] for j in self.J(side)]) - fb if ref else np.zeros(7))

    def shift_hold(self, side, dz, T=1.5, dy=0.0, q=None):
        # 처짐 보상 유지한 채 손끝을 dy·dz(m) 옮김 (방향 유지)
        fb, off = self.hold_offset(side)
        if q is None:
            p = self.fk_pose(side, fb)
            p.position.y += dy
            p.position.z += dz
            q = self.ik(side, p, fb)
        if np.max(np.abs(q - fb)) > math.radians(30):
            raise RuntimeError('IK 해가 튐')
        self.check_path(side, q, f'{side} 트레이 이동')
        if a.check_only:
            return
        pts, ts = [], []
        for k in range(1, 16):
            u = k / 15
            u = u * u * (3 - 2 * u)
            pts.append(fb + (q - fb) * u + off)
            ts.append(T * k / 15)
        self.send_traj(side, self.J(side), pts, ts)

    def plan_level(self, side, q_goal, what, start=None):
        """트레이를 수평으로 유지하며 q_goal 손끝 위치(+ --cart-dx/dy/dz)로 가는 궤적 계획 (처짐 보상 offset 유지).
        수평 기준 = --tray-level-ref 저장 자세(트레이가 책상 위)의 손끝 방향. yaw 는 자유 (관절 한계에서 먼 쪽).
        --cart-pull-cm > 0 이면 가운데 경유점을 몸 쪽(-x)·위로 옮겨 그 점을 지나감. 반환 (점들, 시간들, offset, 시작)"""
        poses = yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml')))
        if start is not None:                    # 시작을 직접 줌 (빼기 단계: 직선으로 뺀 끝점)
            fb, off = np.array(start[0], float), np.array(start[1], float)
        else:
            fb, off = self.hold_offset(side)
        if start is None and a.check_only and not a.cart_here:     # 확인만 할 땐 트레이가 right_receive(+to-dx 2cm 는 무시) 에 있다고 보고 계산
            pz = poses.get('right_receive')
            if pz:
                fb, off = np.array(pz['positions'][:7], dtype=float), np.zeros(7)
                log('  [check-only] 오른팔 시작을 right_receive 저장 자세로 가정')
        self.load_limits()
        if not getattr(self, 'urdf', None):
            raise RuntimeError('robot_description 을 못 읽음')
        ch = Chain(self.urdf, a.base_frame, f'openarm_{side}_hand_tcp', self.J(side))
        ref = poses.get(a.tray_level_ref)
        if ref:
            up = ch.fk(np.array(ref['positions'][:7], dtype=float))[0].T @ np.array([0.0, 0.0, 1.0])
            src = a.tray_level_ref
        else:
            up = ch.fk(fb)[0].T @ np.array([0.0, 0.0, 1.0])
            src = '지금 자세'
        w0 = ch.fk(fb)[0] @ up
        log(f'  수평 기준 {src}: 지금 트레이 기울기 {math.degrees(math.acos(max(-1.0, min(1.0, w0[2])))):.1f}° → 0° 로 맞추며 이동')
        Rs, ps = ch.fk(q_goal)
        sh = np.array([a.cart_dx, a.cart_dy, a.cart_dz]) / 100
        if a.cart_exact:
            qg = q_goal.copy()
        else:
            # 목표: 저장 자세 손끝 + 이동, 트레이 수평, 그리퍼 수평 방향 --cart-yaw (free 면 자유)
            seeds = [q_goal, fb] + [np.array(poses[k]['positions'][:7], dtype=float) for k in
                                     ('right_grap', 'right_hang_start', 'right_standby') if k in poses] + [np.radians([0, 20, 30, 40, 25, 0, 55])]
            RL = _level(Rs, up)
            if str(a.cart_yaw).lower() == 'free':
                Rt = None
            elif str(a.cart_yaw).lower() == 'saved':
                Rt = RL
            else:
                y_now = math.atan2(RL[1, 2], RL[0, 2])
                Rt = _axang([0, 0, 1], math.radians(float(a.cart_yaw)) - y_now) @ RL
            mm = math.radians(a.cart_margin_deg)
            saved = str(a.cart_yaw).lower() == 'saved'
            cands = []
            # 1) 지정 방향 + 수평  2) (saved 면) 방향 자유 + 수평  — 한계 여유 --cart-margin-deg 이상
            for Rtry in ([Rt] + ([None] if saved else [])):
                for sd in seeds:
                    q, ok = ch.solve(sd, Rtry, ps + sh, pref=sd, up=up if Rtry is None else None)
                    if ok and np.min(np.minimum(q - ch.lo, ch.hi - q)) >= mm:
                        cands.append(q)
                if cands:
                    if Rtry is None:
                        log('  저장 방향 그대로는 수평 해가 없음 → 방향(수직축 돌림)만 자유로 두고 수평')
                    break
            if not cands and saved and not np.any(sh):
                tilt_s = math.degrees(math.acos(max(-1.0, min(1.0, (Rs @ up)[2]))))
                log(f'  수평 해가 없음 → 저장 자세 관절값 그대로 (그 자세 트레이 기울기 {tilt_s:.1f}°)')
                cands = [q_goal.copy()]
            if not cands:
                raise RuntimeError(f'{what}: 목표(손끝 {np.round(sh * 100, 1).tolist()} cm, 수평, 방향 {a.cart_yaw}) 자세 없음 — --cart-dx 줄이거나 --cart-yaw 바꾸기')
            if str(a.cart_yaw).lower() == 'saved':      # 직접 맞춘 자세 → 그 팔 모양에 가장 가까운 해
                qg = min(cands, key=lambda q: float(np.max(np.abs(q - q_goal))))
            else:
                qg = min(cands, key=lambda q: abs(q[2])) if a.cart_j3 else cands[0]
            log(f'  목표 자세: J3(외회전) {math.degrees(qg[2]):.0f}° (저장 자세 {math.degrees(q_goal[2]):.0f}°), 해 {len(cands)}개 중')
        # 마지막 접근: 목표 옆(+y, 몸 쪽) 시작점 → 목표까지 -y 직선 (방향·수평 그대로)
        line, q_to = [], qg
        if a.cart_approach_cm > 0:
            Rg_, pg_ = ch.fk(qg)
            for d in (a.cart_approach_cm, a.cart_approach_cm * 0.6, a.cart_approach_cm * 0.35):
                p0_ = pg_ + np.array([0.0, d, a.cart_approach_up]) / 100
                qpre, ok = ch.solve(qg, Rg_, p0_, pref=qg)
                if not ok:
                    continue
                M = max(6, int(math.ceil(d / 1.0)))
                ln, prv, good = [], qpre, True
                for k in range(1, M + 1):
                    u = k / M
                    q, ok = ch.solve(prv, Rg_, p0_ + (pg_ - p0_) * u, pref=qpre + (qg - qpre) * u)
                    if not ok:
                        good = False
                        break
                    ln.append(q)
                    prv = q
                if good:
                    line, q_to = ln, qpre
                    log(f'  마지막 접근: 목표 {d:.0f} cm 몸 쪽(+y){" ·위 %.0f cm" % a.cart_approach_up if a.cart_approach_up else ""} → 오른쪽(-y) 직선 {M}점')
                    break
            else:
                log('  마지막 접근 직선 계산 실패 → 바로 목표로')
        # 경유점 후보: 지정값 → 덜 당기기/더 올리기 → 경유점 없음. 관절 튐·한계·충돌 검사를 통과한 첫 경로
        vias = []
        if a.cart_pull_cm > 0:
            for pull, lift in ((a.cart_pull_cm, a.cart_lift_cm), (a.cart_pull_cm, a.cart_lift_cm + 3),
                               (a.cart_pull_cm * 0.75, a.cart_lift_cm), (a.cart_pull_cm * 0.75, a.cart_lift_cm + 3),
                               (a.cart_pull_cm * 0.5, a.cart_lift_cm + 3)):
                vias.append((pull, lift))
        vias.append(None)
        lm = a.limit_margin_deg
        a.limit_margin_deg = a.cart_margin_deg
        try:
            for via in vias:
                try:
                    segs = [q_to]
                    if via:
                        pm = (ch.fk(fb)[1] + ch.fk(q_to)[1]) / 2 + np.array([-via[0], 0, via[1]]) / 100
                        qm, ok = ch.solve((fb + q_to) / 2, None, pm, pref=(fb + q_to) / 2, up=up)
                        if not ok:
                            raise RuntimeError('경유점 IK 실패')
                        segs = [qm, q_to]
                    pts, qs = [], fb
                    for qe in segs:
                        pp, _ = level_path(ch, qs, qe, up, step_deg=a.cart_step_deg, n_min=a.cart_n)
                        pts += pp
                        qs = qe
                    pts += line
                    N = len(pts)
                    prev, tilt_max = fb, 0.0
                    for k, q in enumerate(pts, start=1):
                        step = float(np.max(np.abs(q - prev)))
                        if step > math.radians(12):
                            raise RuntimeError(f'수평 경로 {k}/{N} 에서 관절이 {math.degrees(step):.0f}° 튐')
                        self.check(side, q, f'{what} {k}/{N}', start=fb)
                        w = ch.fk(q)[0] @ up
                        tilt_max = max(tilt_max, math.degrees(math.acos(max(-1.0, min(1.0, w[2])))))
                        prev = q
                except RuntimeError as e:
                    log(f'  경로 후보 [{"몸 쪽 %.0f cm·위 %.0f cm 경유" % via if via else "경유점 없음"}] 안 됨: {str(e)[:110]}')
                    continue
                log(f'  경로: {"몸 쪽 %.0f cm·위 %.0f cm 경유" % via if via else "경유점 없음"} (관절 한계 여유 {a.cart_margin_deg:.0f}° 기준)')
                break
            else:
                raise RuntimeError(f'{what}: 안전한 수평 경로 없음')
        finally:
            a.limit_margin_deg = lm
        Re, te = ch.fk(pts[-1])
        yaw = lambda z: math.degrees(math.atan2(z[1], z[0]))
        log(f'  끝: 손끝 저장 자세에서 {np.round((te - ps) * 100, 1).tolist()} cm, 그리퍼 방향(수평) {yaw(Re[:, 2]):.0f}° '
            f'(저장 {yaw(Rs[:, 2]):.0f}°; -90° = 바깥 오른쪽), 가장 몸 쪽 x {min(ch.fk(q)[1][0] for q in pts) * 100:.1f} cm')
        dist = float(sum(np.max(np.abs(pts[i] - (pts[i - 1] if i else fb))) for i in range(N)))
        T = max(4.0, 1.5 * dist / a.cart_vel)              # smoothstep 최고 속도 = 평균 1.5배
        ss = np.linspace(0, 1, 2001)
        sm = ss * ss * (3 - 2 * ss)
        ts = [T * float(np.interp(k / N, sm, ss)) for k in range(1, N + 1)]
        log(f'{what}: {N}점, 트레이 기울기 최대 {tilt_max:.1f}°, 관절 이동 {math.degrees(dist):.0f}°, {T:.1f}s (처짐 보상 유지)')
        return pts, ts, off, fb

    def plan_exit(self, side, q_from, off, exit_name, q_exit, straight_only=False):
        """카트 자세에서 빼기: 들어온 길 반대(+y, 몸 쪽) 직선 --exit-cm → exit 자세 위치로 트레이 수평 유지 이동.
        끝 자세 = 저장 자세(exit_name) 관절값 (--exit-level 1 이면 수평 유지 먼저 시도).
        반환 [(점들, 시간들), ...] (직선, 수평 경로)"""
        self.load_limits()
        ch = Chain(self.urdf, a.base_frame, f'openarm_{side}_hand_tcp', self.J(side))
        segs = []
        q0 = np.array(q_from, float)
        if a.cart_exit_cm > 0:
            R0, p0 = ch.fk(q0)
            for d in (a.cart_exit_cm, a.cart_exit_cm * 0.6, a.cart_exit_cm * 0.35):
                p1 = p0 + np.array([0.0, d, a.cart_exit_up_cm]) / 100
                M = max(6, int(math.ceil(d / 1.0)))
                try:
                    ln = line_path(ch, q0, R0, p0, R0, p1, M, pref=q0)
                    prev = q0
                    lm = a.limit_margin_deg
                    a.limit_margin_deg = a.cart_margin_deg
                    try:
                        for k, q in enumerate(ln, start=1):
                            if np.max(np.abs(q - prev)) > math.radians(12):
                                raise RuntimeError(f'{k}/{M} 에서 관절 튐')
                            self.check(side, q, f'빼기 직선 {k}/{M}', start=q0)
                            prev = q
                    finally:
                        a.limit_margin_deg = lm
                except RuntimeError as e:
                    log(f'  빼기 직선 {d:.0f} cm 안 됨: {str(e)[:110]}')
                    continue
                dist = float(sum(np.max(np.abs(ln[i] - (ln[i - 1] if i else q0))) for i in range(M)))
                T = max(3.0, 1.5 * dist / a.cart_vel)
                ss = np.linspace(0, 1, 2001)
                sm = ss * ss * (3 - 2 * ss)
                ts = [T * float(np.interp(k / M, sm, ss)) for k in range(1, M + 1)]
                log(f'  빼기 1: 몸 쪽(+y) {d:.0f} cm{" ·위 %.0f cm" % a.cart_exit_up_cm if a.cart_exit_up_cm else ""} 직선 {M}점, {T:.1f}s')
                segs.append((ln, ts))
                q0 = ln[-1]
                break
            else:
                log('  빼기 직선 실패 → 바로 exit 자세로 (수평 경로)')
        if straight_only:                         # --rack-direct: 직선 빼기만 (안 됐으면 빈 목록 → 예전 길)
            return segs
        if exit_name == 'right_receive':
            # 2) 갈 때 길을 거꾸로: 수평 유지, 몸 쪽 경유점(거치대 피하기), 끝 = 저장 right_receive 관절값
            keep = {k: getattr(a, k) for k in ('cart_approach_cm', 'cart_pull_cm', 'cart_dx', 'cart_dy', 'cart_dz', 'cart_yaw', 'cart_exact')}
            a.cart_approach_cm, a.cart_pull_cm = 0.0, getattr(a, 'pull0', a.cart_pull_cm)
            a.cart_dx = a.cart_dy = a.cart_dz = 0.0
            a.cart_yaw, a.cart_exact = 'saved', True
            try:
                pts, ts, _, _ = self.plan_level(side, q_exit, '빼기 2: → right_receive (트레이 수평, 갈 때 반대)', start=(q0, off))
            finally:
                for k, v in keep.items():
                    setattr(a, k, v)
            segs.append((pts, ts))
            return segs
        # 2) exit 저장 자세 관절값으로. 공구는 OMX 가 가져가 트레이가 비었으니 기본은 관절 보간 (기울기만 로그)
        #    (오프라인: hang_start 위치에선 J7 한계 때문에 수평 해가 없음, 관절 보간이면 끝에서 7.5° 기울기)
        pts = None
        if a.cart_exit_level:
            keep = {k: getattr(a, k) for k in ('cart_approach_cm', 'cart_pull_cm', 'cart_dx', 'cart_dy', 'cart_dz', 'cart_yaw', 'cart_exact')}
            a.cart_approach_cm, a.cart_pull_cm = 0.0, 0.0
            a.cart_dx = a.cart_dy = a.cart_dz = 0.0
            a.cart_yaw, a.cart_exact = 'saved', False
            try:
                pts, ts, _, _ = self.plan_level(side, q_exit, f'빼기 2: → {exit_name} (트레이 수평)', start=(q0, off))
            except RuntimeError as e:
                log(f'  빼기 2 수평 경로 안 됨 → 관절 보간: {str(e)[:100]}')
                pts = None
            finally:
                for k, v in keep.items():
                    setattr(a, k, v)
        if pts is None:
            mv = float(np.max(np.abs(q_exit - q0)))
            N = max(12, int(math.ceil(math.degrees(mv) / a.cart_step_deg)))
            pts = [q0 + (q_exit - q0) * k / N for k in range(1, N + 1)]
            ref = yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml'))).get(a.tray_level_ref)
            up = ch.fk(np.array(ref['positions'][:7], float))[0].T @ np.array([0.0, 0.0, 1.0]) if ref else None
            tilt = 0.0
            for k, q in enumerate(pts, start=1):
                self.check(side, q, f'빼기 2 {k}/{N}', start=q0)
                if up is not None:
                    tilt = max(tilt, math.degrees(math.acos(max(-1.0, min(1.0, (ch.fk(q)[0] @ up)[2])))))
            T = max(3.0, 1.5 * mv / a.cart_vel)
            ss = np.linspace(0, 1, 2001)
            sm = ss * ss * (3 - 2 * ss)
            ts = [T * float(np.interp(k / N, sm, ss)) for k in range(1, N + 1)]
            log(f'  빼기 2: → {exit_name} 관절 보간 {N}점, 관절 이동 {math.degrees(mv):.0f}°, 트레이 기울기 최대 {tilt:.1f}°, {T:.1f}s')
        segs.append((pts, ts))
        return segs

    def settle(self, side, target, off, what, iters=4, tol_deg=0.15, gain=0.8, step_deg=2.0, max_deg=8.0):
        """도착 후 실제값(처짐)을 재서 offset 을 고쳐 다시 보냄 → 끝 자세를 목표대로 (tray_grasp_demo 와 같은 방식)"""
        off = np.array(off, float)
        e = np.zeros(7)
        for k in range(iters + 1):
            time.sleep(0.25)
            e = target - self.cur(side)
            if np.max(np.abs(e)) < math.radians(tol_deg) or k == iters:
                break
            off = np.clip(off + np.clip(gain * e, -math.radians(step_deg), math.radians(step_deg)),
                          -math.radians(max_deg), math.radians(max_deg))
            self.send_many([(side, [target + off], [0.5])])
        j = int(np.argmax(np.abs(e)))
        log(f'  [처짐 보정] {what}: 끝 오차 최대 J{j + 1} {math.degrees(e[j]):+.2f}°, offset {np.round(np.degrees(off), 1).tolist()}')
        return off

    def check_both(self, plans, what, n=40):
        """두 팔 궤적 [(side, 시작, 점들, 시간들)] 을 같은 시각끼리 맞춰 두 팔 함께 충돌 검사"""
        T = max(ts[-1] for _, _, _, ts in plans)
        for k in range(1, n + 1):
            t = T * k / n
            names, pos = [], []
            for side, q0, pts, ts in plans:
                tt = [0.0] + list(ts)
                qq = np.array([q0] + list(pts))
                q = np.array([np.interp(t, tt, qq[:, i]) for i in range(7)])
                names += self.J(side)
                pos += [float(v) for v in q]
            r = GetStateValidity.Request()
            r.robot_state.joint_state = JointState(name=names, position=pos)
            r.robot_state.is_diff = True
            r.group_name = 'left_arm'
            res = self.wait(self.valid.call_async(r), 5.0)
            if not res.valid:
                c = ', '.join(sorted({f'{x.contact_body_1}↔{x.contact_body_2}' for x in res.contacts})[:4])
                raise RuntimeError(f'안전: {what} {t:.1f}s — 두 팔 충돌 ({c or "이유 미상"})')

    def send_many(self, items):
        """[(side, 점들, 시간들)] 을 동시에 보내고 모두 끝날 때까지 기다림"""
        ghs = []
        for side, pts, ts in items:
            jt = JointTrajectory(joint_names=self.J(side))
            for q, t in zip(pts, ts):
                jt.points.append(JointTrajectoryPoint(positions=[float(v) for v in q],
                                                      time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
            g = FollowJointTrajectory.Goal()
            g.trajectory = jt
            gh = self.wait(self.jtc[side].send_goal_async(g), 5.0)
            if not gh.accepted:
                raise RuntimeError(f'{side} JTC 거부 (JTC 모드인지)')
            ghs.append((side, gh.get_result_async()))
        for side, fut in ghs:
            res = self.wait(fut, 90.0)
            if res.result.error_code != 0:
                raise RuntimeError(f'{side} 궤적 실패 {res.result.error_code}')

    def line_move(self, side, q0, R1, p1, what, vel=0.3, n=10, R0=None):
        """손끝 직선 이동 (URDF 체인, 남는 자유도는 한계에서 먼 쪽). 점마다 안전 검사 후 궤적 한 번에."""
        self.load_limits()
        if not getattr(self, 'urdf', None):
            raise RuntimeError('robot_description 을 못 읽음')
        ch = Chain(self.urdf, a.base_frame, f'openarm_{side}_hand_tcp', self.J(side))
        Rs, ps = ch.fk(q0)
        pts = line_path(ch, q0, Rs if R0 is None else R0, ps, R1, p1, n)
        prev = q0
        for k, q in enumerate(pts, start=1):
            if np.max(np.abs(q - prev)) > math.radians(10):
                raise RuntimeError(f'{what}: 직선 {k}/{n} 에서 관절 {math.degrees(np.max(np.abs(q - prev))):.0f}° 튐')
            self.check(side, q, f'{what} {k}/{n}', start=q0 if k <= 3 else None)
            prev = q
        if a.check_only:
            log(f'  [check-only] {what} 안전 OK (안 움직임)')
            return pts[-1]
        dist = float(sum(np.max(np.abs(pts[i] - (pts[i - 1] if i else q0))) for i in range(n)))
        T = max(1.5, 1.5 * dist / vel)
        self.send_traj(side, self.J(side), pts, [T * (k / n) for k in range(1, n + 1)])
        return pts[-1]

    def jiggle(self, side):
        # 지금 보내고 있는 값(reference)과 실제값 차이 = 처짐 보상 → 그대로 더해서 보냄
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
        fb = self.cur(side)
        ref = self.ref.get(side)
        off = np.array([ref[j] for j in self.J(side)]) - fb if ref else np.zeros(7)
        log(f'  오른팔 보상 유지 offset(°) {np.round(np.degrees(off), 2).tolist()}')
        p0 = self.fk_pose(side, fb)
        wps = []
        amp = a.jiggle_cm / 100
        R0 = q2R(p0.orientation)
        for ax in ([a.jiggle_rot_axis] if a.jiggle_mode == 'rot' else list(a.jiggle_axes)):
            for _ in range(a.jiggle_n):
                for sgn in (1, -1):
                    w = Pose()
                    w.orientation = p0.orientation
                    w.position.x, w.position.y, w.position.z = p0.position.x, p0.position.y, p0.position.z
                    if a.jiggle_mode == 'rot':
                        # 손끝 점을 중심으로 베이스 ax 축 둘레로 ±jiggle_deg 기울임 (트레이가 좌우로 까딱)
                        k = R0[:, 'xyz'.index(ax[1])] if ax.startswith('t') else np.eye(3)['xyz'.index(ax)]
                        th = sgn * math.radians(a.jiggle_deg)
                        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
                        w.orientation = R2q((np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K) @ R0)
                    else:
                        setattr(w.position, ax, getattr(w.position, ax) + sgn * amp)
                    wps.append(w)
            wps.append(p0)
        # 각 경유점을 IK 로 (짧은 이동이라 이어진 해), 점마다 jiggle_t 초
        seed = fb
        pts, ts = [], []
        t = 0.0
        for w in wps:
            q = self.ik(side, w, seed)
            if np.max(np.abs(q - seed)) > math.radians(10):
                raise RuntimeError('흔들기 IK 해가 튐 — --jiggle-deg / --jiggle-cm 줄이기')
            self.check(side, q, '트레이 흔들기', start=fb)
            seed = q
            t += a.jiggle_t
            pts.append(q + off)
            ts.append(t)
        self.send_traj(side, self.J(side), pts, ts)

    def wait(self, fut, t):
        end = time.time() + t
        while rclpy.ok() and not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            raise RuntimeError('응답 시간 초과')
        return fut.result()

    def arm_do(self, t=60.0, **kw):
        g = ArmMove.Goal()
        for k, v in kw.items():
            setattr(g, k, v)
        gh = self.wait(self.arm.send_goal_async(g), 5.0)
        if not gh.accepted:
            raise RuntimeError(f'arm_node 가 거부: {kw}')
        r = self.wait(gh.get_result_async(), t).result
        return r

    def must(self, what, **kw):
        r = self.arm_do(**kw)
        if not r.ok:
            raise RuntimeError(f'{what} 실패: {r.message}')
        log(f'  {what} OK (오차 {r.err_deg:.1f}°)')
        return r

    def has_pose(self, name):
        return self.arm_do(t=5.0, skill='has_pose', pose=name).ok

    def per_tool(self, base):
        # --pose-tool 이 있으면 모든 공구가 그 공구 자세를 같이 씀 (12-19: 공구 자세 통일, 기본 hammer)
        for n in ([f'{base}_{a.pose_tool}'] if a.pose_tool else []) + [f'{base}_{MODEL}', base]:
            if self.has_pose(n):
                return n
        return None


def resolve_cart():
    """--cart 저장 자세에 맞춰 기본값: right_cart_omx(사용자가 직접 맞춘 자세) → 그 방향 그대로(수평만), (--cart right_cart_omx 로 지정할 때),
    기본 right_cart_above + x 10·y -2·z -2 cm·그리퍼 -45° (12-18 선택: 손목 우선) [사용자 12-18: 사진 자세(x12·y-3·-60°)에서 z -2, y 몸 쪽 1]."""
    poses = yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml'))) or {}
    if a.cart in poses and poses[a.cart].get('arm', 'right') != 'right':
        log(f'  {a.cart} 는 {poses[a.cart].get("arm")} 팔 자세 → 무시 (pose_tuner --arm right 로 다시 저장)')
        poses.pop(a.cart)
    if a.cart == 'right_cart_omx' and a.cart not in poses:
        log('  right_cart_omx 저장 자세 없음 → right_cart_above + 보정값 사용')
        a.cart = 'right_cart_above'
    exact = a.cart == 'right_cart_omx'
    for k, v_exact, v_old in (('cart_dx', 0.0, 10.0), ('cart_dy', 0.0, -2.0), ('cart_dz', 0.0, -2.0), ('cart_yaw', 'saved', '-45')):
        if getattr(a, k) is None:
            setattr(a, k, v_exact if exact else v_old)
    log(f'  트레이 목표: {a.cart} + x {a.cart_dx:+.0f}·y {a.cart_dy:+.0f}·z {a.cart_dz:+.0f} cm, 그리퍼 방향 {a.cart_yaw}')


def stage(name, p):
    """task_runner 가 읽는 진행 표시 (TaskEvent RUNNING stage·progress)"""
    print(f'@@stage {name} {p:.2f}', flush=True)


def do_exit(n, ex_name, q_ex, place):
    """카트 자세(지금 자리)에서 빼기: +y 직선 → ex_name. place 면 그다음 트레이 거치대에 놓고 그리퍼 열고 standby"""
    t1 = time.time()
    stage('retreat', 0.1)
    n.must('오른팔 JTC', skill='mode', arm='right', controller='jtc')
    fb2, off2 = n.hold_offset('right')      # 지금 실제값 + 처짐 offset 기준으로 계획
    direct = bool(place and a.rack_direct)
    segs = n.plan_exit('right', fb2, off2, ex_name, q_ex, straight_only=direct)
    if direct and not segs:
        log('  rack-direct: 직선 빼기가 안 돼 예전 길(right_receive 경유)로')
        direct = False
        segs = n.plan_exit('right', fb2, off2, ex_name, q_ex)
    straight = a.cart_exit_cm > 0 and len(segs) >= (1 if direct else 2)   # 첫 구간이 +y 직선 빼기
    for i, (seg_pts, seg_ts) in enumerate(segs):
        if i == len(segs) - 1 and not direct:
            stage('to_receive' if place else 'to_exit', 0.3)
        n.send_many([('right', [q + off2 for q in seg_pts], seg_ts)])
        if i == 0 and straight:
            stage('cleared', 0.2)           # 트레이가 OMX 쪽에서 몸 쪽으로 빠짐 (main 이 이때 모바일 confirm 을 보낼 수 있음)
    if direct:
        n.settle('right', segs[-1][0][-1], off2, '직선 빼기 끝')
        log(f'  직선 빼기 끝 ({time.time() - t1:.1f}s) → right_receive 안 거치고 바로 거치대로')
    else:
        n.settle('right', segs[-1][0][-1], off2, ex_name)
        log(f'  {ex_name} 도착 ({time.time() - t1:.1f}s)')
    if place:
        stage('placing', 0.6)
        env = dict(os.environ, PYTHONUNBUFFERED='1')
        cmd = [sys.executable, os.path.join(HERE, 'tray_grasp_demo.py'), '--yes', '--place-only'] + shlex.split(a.tray_args)
        log('트레이 거치대에 놓기: ' + ' '.join(cmd[1:]))
        r = subprocess.run(cmd, stdin=subprocess.DEVNULL, env=env)
        if r.returncode != 0:
            raise RuntimeError(f'트레이 놓기 실패 (exit {r.returncode})')
        stage('standby', 1.0)
        log(f'  트레이 놓고 standby ({time.time() - t1:.1f}s)')
    else:
        log('  트레이는 쥔 채')


def cart_demo(n):
    """오른팔만: right_receive → (몸 쪽 경유점, 트레이 수평) → cart_above(+cart-dx). 반복이면 수평 유지로 receive 복귀."""
    poses = yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml')))
    if a.cart not in poses or 'right_receive' not in poses or poses[a.cart].get('arm', 'right') != 'right':
        raise RuntimeError(f'right_receive / {a.cart} (오른팔) 저장 자세 없음')
    q_rec = np.array(poses['right_receive']['positions'][:7], dtype=float)
    q_cart = np.array(poses[a.cart]['positions'][:7], dtype=float)
    log(f'데모: 오른팔 right_receive → {a.cart} (x {a.cart_dx:+.0f} cm), 트레이 수평, {a.cart_cycles}회')
    a.pull0 = a.cart_pull_cm                     # --cart-here 가 0 으로 바꿔도 빼서 돌아갈 땐 거치대 피하기 경유점 씀
    place = a.cart_exit == 'tray'
    ex_name, q_ex = None, None
    if place:
        ex_name, q_ex = 'right_receive', q_rec
    for nm in ([] if place else [x for x in (a.cart_exit, 'right_take_start', 'right_hang_start') if x] if a.cart_exit else []):
        pz = poses.get(nm)
        if pz and pz.get('arm', 'right') == 'right':
            ex_name, q_ex = nm, np.array(pz['positions'][:7], dtype=float)
            break
        log(f'  빼기 자세 {nm} (오른팔) 없음 → 다음 후보')
    if a.cart_exit and not place and ex_name is None:
        raise RuntimeError('빼기 자세 없음 (right_take_start / right_hang_start)')
    if a.tray_home:
        # main_service tray_home: 지금 자리(카트 자세, 트레이 쥔 채)에서 바로 빼서 거치대에 놓기
        if not ex_name:
            raise RuntimeError('--tray-home 인데 --cart-exit 가 비었음')
        fb0, off0 = n.hold_offset('right')
        far = math.degrees(float(np.max(np.abs(fb0 + off0 - q_cart))))
        if far > a.tray_home_tol_deg:
            raise RuntimeError(f'오른팔이 {a.cart} 에 있지 않음 (관절 최대 {far:.0f}° 차이 > {a.tray_home_tol_deg:.0f}°). '
                               f'tray_home 은 pick_tool 끝(트레이 든 채 {a.cart}) 에서만 — 먼저 oa_cycle <tool> 또는 oa_cart')
        direct = place and a.rack_direct
        log(f'tray_home: 지금 자리 → +y 직선 빼기 → ' + ('바로 트레이 거치대에 놓기 → standby' if direct else
            ex_name + (' → 트레이 거치대에 놓기 → standby' if place else '')))
        if a.check_only:
            fb, off = n.hold_offset('right')
            if not (direct and n.plan_exit('right', fb, off, ex_name, q_ex, straight_only=True)):
                n.plan_exit('right', fb, off, ex_name, q_ex)
            if direct:
                log('  [check-only] 거치대로 가는 길은 tray_grasp_demo 가 그때 계획 (여기서는 직선 빼기만 검사)')
            log('  [check-only] 안전 OK (안 움직임)')
            return
        do_exit(n, ex_name, q_ex, place)
        return
    if place:
        log('카트 도착 후 Enter(= main 명령 대신) → +y 직선 빼기 → right_receive → 트레이 거치대에 놓기 → 그리퍼 열기 → standby')
    elif ex_name:
        log(f'카트 도착 후 Enter(= main 명령 대신) → {ex_name} 쪽으로 빼기')
    if a.cart_here:
        a.cart_pull_cm = 0.0
        a.cart_cycles = 1
    if a.cart_tray and not a.check_only:
        env = dict(os.environ, PYTHONUNBUFFERED='1')
        cmd = [sys.executable, os.path.join(HERE, 'tray_grasp_demo.py'), '--yes'] + shlex.split(a.tray_args)
        log('트레이 집기 → right_receive: ' + ' '.join(cmd[1:]))
        t0 = time.time()
        r = subprocess.run(cmd, stdin=subprocess.DEVNULL, env=env)
        if r.returncode != 0:
            raise RuntimeError(f'트레이 데모 실패 (exit {r.returncode})')
        log(f'  트레이 들고 right_receive ({time.time() - t0:.1f}s)')
    if not a.check_only and not a.cart_here and not a.cart_tray:
        n.must('오른팔 JTC', skill='mode', arm='right', controller='jtc')
        _, off0 = n.hold_offset('right')            # 실제값은 처져 있으니 컨트롤러 명령값(= 실제 + offset) 으로 비교
        if np.max(np.abs(n.cur('right') + off0 - q_rec)) > math.radians(2):
            # right_receive 자체가 J7 한계에 6° 정도 붙은 저장 자세 → 저장 자세 이동은 arm_node 로 (8° 검사 대상 아님)
            n.must('오른팔 → right_receive', skill='joint', arm='right', pose='right_receive', vel=0.3)
        if a.cart_grip > 0:
            n.must('오른팔 그리퍼 열기', skill='grip', arm='right', value=0.042)
            input('  트레이를 그리퍼에 대 주고 Enter (닫기) > ')
            n.must('오른팔 그리퍼 닫기', skill='grip', arm='right', value=float(a.cart_grip))
            time.sleep(1.0)
    for c in range(1, max(1, a.cart_cycles) + 1):
        log(f'[{c}/{a.cart_cycles}] → {a.cart}')
        t0 = time.time()
        pts, ts, off, _ = n.plan_level('right', q_cart, f'오른팔 트레이 → {a.cart} (수평 유지)')
        if a.check_only:
            if ex_name:
                n.plan_exit('right', pts[-1], off, ex_name, q_ex)
            log('  [check-only] 안전 OK (안 움직임)')
            return
        n.send_many([('right', [q + off for q in pts], ts)])
        n.settle('right', pts[-1], off, a.cart)
        log(f'  도착 ({time.time() - t0:.1f}s)')
        if c == a.cart_cycles:
            if ex_name:
                input('  Enter: OMX 가 공구를 집어 올렸으면 팔 빼기 (실제는 main 명령 tray_home = --tray-home) > ')
                do_exit(n, ex_name, q_ex, place)
            break
        input('  Enter: 수평 유지로 right_receive 복귀 > ')
        ex = a.cart_exact
        a.cart_exact = True          # 돌아올 땐 저장 자세 right_receive 그대로
        try:
            pts, ts, off, _ = n.plan_level('right', q_rec, '오른팔 트레이 → right_receive (수평 유지)')
        finally:
            a.cart_exact = ex
        n.send_many([('right', [q + off for q in pts], ts)])
        n.settle('right', pts[-1], off, 'right_receive')
        log('  right_receive 도착')
    log('끝. 오른팔은 그 자리 (JTC)')


def main():
    rclpy.init()
    n = Run()
    for c, name in ((n.arm, 'arm_node/move'), (n.pol, 'policy_node/run')):
        if a.cart_only and c is n.pol:
            continue
        if not c.wait_for_server(timeout_sec=5.0):
            sys.exit(f'{name} 없음 (arm_node / policy_node 실행 확인)')

    for c, name in ((n.fk, '/compute_fk'), (n.ikc, '/compute_ik'), (n.valid, '/check_state_validity')):
        if not c.wait_for_service(timeout_sec=5.0):
            sys.exit(f'{name} 없음 (MoveIt 확인)')
    if a.cart:
        resolve_cart()
    if a.cart_only:
        failed = False
        try:
            cart_demo(n)
        except (RuntimeError, KeyboardInterrupt) as ex:
            log(f'중단: {ex}')
            failed = True
        n.destroy_node()
        rclpy.try_shutdown()
        if failed:
            sys.exit(1)
        return
    handover = n.per_tool('left_handover')
    exit_pose = n.per_tool('left_release_exit')
    if handover is None:
        sys.exit('left_handover 자세 없음')
    log(f'옵션: {" ".join(sys.argv[1:])}')
    log(f'공구 {a.tool} (모델 act_pick_{MODEL}), 전달 자세 {handover}, 빼기 {exit_pose or "J4 -10°"}')

    tray = None
    pol_gh = None
    t0 = time.time()
    try:
        if a.check_only:
            log('[check-only] 정책·트레이 건너뜀. 지금 자세 기준으로 트레이 이동·놓는 자세만 계산·검사 (팔 안 움직임)')
            pol_t, tray_done = 0.0, {'t': 0.0}
        if a.ee_dx_cm is not None and not a.check_only:
            cli = n.create_client(SetParameters, '/policy_node/set_parameters')
            if not cli.wait_for_service(timeout_sec=3.0):
                raise RuntimeError('/policy_node/set_parameters 없음')
            req = SetParameters.Request(parameters=[Parameter(name='ee_dx_cm', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(a.ee_dx_cm)))])
            res = n.wait(cli.call_async(req), 5.0)
            if not res.results[0].successful:
                raise RuntimeError(f'ee_dx_cm 설정 실패: {res.results[0].reason} (policy_node 패치·재시작 확인)')
            log(f'policy_node ee_dx_cm = {a.ee_dx_cm} cm')
        # 0 왼팔 forward
        if not a.check_only:
            n.must('왼팔 forward', skill='mode', arm='left', controller='forward')

        if not a.check_only:
            # 1 동시에 시작
            env = dict(os.environ, PYTHONUNBUFFERED='1')
            cmd = [sys.executable, os.path.join(HERE, 'tray_grasp_demo.py'), '--yes'] + shlex.split(a.tray_args)
            log('오른팔 트레이 시작: ' + ' '.join(cmd[1:]))
            tray = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, env=env)
            tray_done = {}

            def pump():
                for line in tray.stdout:
                    print(f'    [트레이] {line.rstrip()}', flush=True)
                tray.wait()
                tray_done['t'] = time.time() - t0
            threading.Thread(target=pump, daemon=True).start()

            g = PolicyRun.Goal()
            g.tool, g.ckpt, g.timeout_sec, g.auto_stop = MODEL, a.ckpt, float(a.policy_timeout), True
            log(f'왼팔 ACT 시작 (act_pick_{MODEL})')
            stage('picking', 0.1)
            pol_gh = n.wait(n.pol.send_goal_async(g), 10.0)
            if not pol_gh.accepted:
                raise RuntimeError('policy_node 가 거부')
            pol_fut = pol_gh.get_result_async()

            # 둘 다 끝날 때까지
            pol_t, said = None, False
            pz_all = yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml')))
            pe_name = next((k for k in ([f'left_pick_end_{a.pose_tool}'] if a.pose_tool else []) + [f'left_pick_end_{MODEL}']
                            if (pz_all.get(k) or {}).get('arm', 'left') == 'left' and k in pz_all), f'left_pick_end_{MODEL}')
            pe = pz_all.get(pe_name)
            q_end = np.array(pe['positions'][:7], dtype=float) if pe and pe.get('arm', 'left') == 'left' else None
            if a.early_stop and q_end is None:
                log(f'  early-stop: {pe_name} (왼팔) 저장 자세 없음 → 뒤로 빠져 멈춤 조건만')
            grip_since, early_sent, last_chk = None, False, 0.0
            x_grip, still_hist = None, []
            while True:
                rclpy.spin_once(n, timeout_sec=0.05)
                # 트레이가 준비됐는데 왼팔이 이미 잡고 끝 자세 근처면 정책을 일찍 끝냄 (정책 자동정지가 늦을 때 공백 줄이기)
                if a.early_stop and pol_t is None and not early_sent and time.time() - last_chk > 0.2:
                    last_chk = time.time()
                    f = n.q.get('openarm_left_finger_joint1')
                    gripped = f is not None and a.grip_ok_min < f < a.grip_ok_max
                    ql = n.cur('left')
                    if gripped and grip_since is None:
                        try:
                            x_grip = n.fk_pose('left', ql).position.x          # 잡은 자리 손끝 x
                        except Exception:  # noqa: BLE001
                            x_grip = None
                    grip_since = (grip_since or time.time()) if gripped else None
                    if not gripped:
                        x_grip = None
                    still_hist = [(t_, q_) for t_, q_ in still_hist if time.time() - t_ <= a.early_still_s] + [(time.time(), ql)]
                    if 't' in tray_done and grip_since and time.time() - grip_since > a.early_grip_s:
                        err = math.degrees(float(np.max(np.abs(ql - q_end)))) if q_end is not None else 999.0
                        if err < a.early_end_deg:
                            log(f'왼팔 잡은 채 {pe_name} 까지 {err:.0f}° (finger {f:.4f}) + 트레이 준비 → ACT 일찍 끝냄')
                            pol_gh.cancel_goal_async()
                            early_sent = True
                        elif x_grip is not None and time.time() - still_hist[0][0] >= a.early_still_s * 0.9:
                            # 끝 자세와 달라도: 잡은 자리에서 충분히 뒤로 빠졌고 멈춰 있으면 끝 (12-19: 끝 자세 50° 차이로 60s 기다림)
                            mv = math.degrees(max(float(np.max(np.abs(q_ - ql))) for _, q_ in still_hist))
                            try:
                                back = (x_grip - n.fk_pose('left', ql).position.x) * 100
                            except Exception:  # noqa: BLE001
                                back = 0.0
                            if back >= a.early_back_cm and mv < a.early_still_deg:
                                log(f'왼팔 잡은 채 {back:.1f} cm 뒤로 빠져 {a.early_still_s:.1f}s 멈춤 (끝 자세 차 {err:.0f}°, finger {f:.4f}) '
                                    f'+ 트레이 준비 → ACT 일찍 끝냄')
                                pol_gh.cancel_goal_async()
                                early_sent = True
                if pol_t is None and pol_fut.done():
                    pol_t = time.time() - t0
                    pr = pol_fut.result().result
                    log(f'왼팔 ACT 끝 {pol_t:.1f}s: {pr.state} (finger {pr.finger:.3f}) {pr.message}')
                    if not pr.ok:
                        if a.grip_ok_min < pr.finger < a.grip_ok_max:
                            log(f'왼팔 ACT 는 {pr.state} 로 끝났지만 잡은 상태 (finger {pr.finger:.4f}, '
                                f'{a.grip_ok_min}~{a.grip_ok_max}) → 계속 진행')
                        else:
                            raise RuntimeError(f'왼팔 ACT 실패: {pr.state} (finger {pr.finger:.4f} — 안 잡힘)')
                if 't' in tray_done and tray.returncode != 0:
                    raise RuntimeError(f'트레이 데모 실패 (exit {tray.returncode})')
                if pol_t is not None and 't' not in tray_done and not said:
                    log('왼팔 대기 중 — 트레이가 right_receive 에 올 때까지')
                    said = True
                if pol_t is not None and 't' in tray_done:
                    break
                if time.time() - t0 > max(a.tray_timeout, a.policy_timeout + 30):
                    raise RuntimeError('시간 초과')
        log(f'둘 다 준비: 왼팔 {pol_t:.1f}s, 트레이 {tray_done["t"]:.1f}s')
        stage('handover', 0.5)

        # 2 공간 확보 + 놓는 자세
        if a.right_dy_cm or a.right_down_max > 0:
            fb, _ = n.hold_offset('right')
            p0 = n.fk_pose('right', fb)
            q_r, best = None, None
            dz = a.right_down_max
            while dz >= -1e-6:
                p = Pose()
                p.orientation = p0.orientation
                p.position.x, p.position.y, p.position.z = p0.position.x, p0.position.y + a.right_dy_cm / 100, p0.position.z - dz / 100
                try:
                    q = n.ik('right', p, fb)
                    if np.max(np.abs(q - fb)) < math.radians(30):
                        n.check_path('right', q, '트레이 이동 후보')
                        q_r, best = q, dz
                        break
                except RuntimeError as e:
                    log(f'  트레이 {dz:.0f} cm 아래: 안 됨 ({str(e)[:60]})')
                dz -= 1.0
            if q_r is None:
                log('  트레이 옮길 자리 못 찾음 → 그대로')
            else:
                log(f'오른팔 트레이 → 오른쪽 {-a.right_dy_cm:.0f} cm, 아래 {best:.0f} cm (보상 유지)')
                n.shift_hold('right', 0, q=q_r)
        pz = yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml')))[handover]
        q_h = np.array(pz['positions'][:7], dtype=float)
        ph = n.fk_pose('left', q_h)
        ph.position.z += a.drop_up_cm / 100
        ph.position.y += a.drop_dy_cm / 100
        ph.position.x += a.drop_dx_cm / 100
        oh_orig = ph.orientation                  # 저장 자세 손끝 방향 (빼기 후보용)
        Rh = q2R(ph.orientation)
        ai = 'xyz'.index(a.drop_axis)
        cur_ax = Rh[:, ai]
        tilt0 = math.degrees(math.acos(max(-1.0, min(1.0, -cur_ax[2]))))
        if a.drop_vertical > 0:
            k = np.cross(cur_ax, [0.0, 0.0, -1.0])
            ang = math.radians(tilt0) * a.drop_vertical
            if np.linalg.norm(k) > 1e-6 and ang > 1e-4:
                k /= np.linalg.norm(k)
                K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
                Rr = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
                ph.orientation = R2q(Rr @ Rh)
        tilt1 = math.degrees(math.acos(max(-1.0, min(1.0, -q2R(ph.orientation)[:, ai][2]))))
        q_drop, used_tilt = None, 0.0
        R_base = q2R(ph.orientation)
        tilts = [a.drop_tilt_deg * f for f in (1.0, 2 / 3, 1 / 3)] + [0.0] if a.drop_tilt_deg else [0.0]
        for tilt in tilts:
            # 베이스 y 축 둘레로 +tilt → 손끝(공구) 이 -x 쪽으로 기울어짐
            th = math.radians(tilt)
            Ry = np.array([[math.cos(th), 0, math.sin(th)], [0, 1, 0], [-math.sin(th), 0, math.cos(th)]])
            ori = R2q(Ry @ R_base)
            for extra in (0.0, 0.02, 0.04):
                pp = Pose()
                pp.orientation = ori
                pp.position.x, pp.position.y, pp.position.z = ph.position.x, ph.position.y, ph.position.z + extra
                try:
                    qd = n.ik('left', pp, q_h)
                    jmp = math.degrees(np.max(np.abs(qd - q_h)))
                    if jmp > a.max_jump_deg:
                        raise RuntimeError(f'IK 해가 저장 자세에서 {jmp:.0f}° 바뀜')
                    n.check_path('left', qd, f'놓는 자세 (-x 기울기 {tilt:.0f}°, +{extra * 100:.0f} cm)')
                except RuntimeError as e:
                    log(f'  놓는 자세 후보 (-x 기울기 {tilt:.0f}°, +{extra * 100:.0f} cm) 안 됨: {str(e)[:80]}')
                    continue
                q_drop, used_tilt, ph = qd, tilt, pp
                break
            if q_drop is not None:
                break
        if q_drop is not None:
            tilt1 = math.degrees(math.acos(max(-1.0, min(1.0, -q2R(ph.orientation)[:, ai][2]))))
            log(f'  공구 -x 쪽 기울기 {used_tilt:.0f}°')
        if q_drop is None:
            raise RuntimeError('놓는 자세 IK 실패 — --drop-vertical 0.6 처럼 덜 세우기')
        log(f'  놓는 점 이동: x {a.drop_dx_cm:+.1f} cm, y {a.drop_dy_cm:+.1f} cm, 위 {a.drop_up_cm:.1f} cm')
        log(f'왼팔 → {handover} 손끝 위 {(ph.position.z - n.fk_pose("left", q_h).position.z) * 100:.1f} cm, '
            f'손끝 {a.drop_axis}축 수직에서 {tilt0:.0f}° → {tilt1:.0f}° (관절 차 최대 {math.degrees(np.max(np.abs(q_drop - q_h))):.0f}°)')
        if not a.check_only:
            n.must('왼팔 JTC', skill='mode', arm='left', controller='jtc')
        n.joint_to('left', q_drop, vel=0.4, what='왼팔 놓는 자세')
        log('  도착')
        # 3 놓기 → 위로 빼기
        if not a.check_only:
            n.must('왼팔 그리퍼 열기', skill='grip', arm='left', value=float(a.release_open), fast=True)
            time.sleep(a.release_wait)
        if a.drop_vertical > 0 or not exit_pose:
            # 후보를 차례로 (손끝 직선, URDF 체인 — 남는 자유도로 손목 관절 한계를 피함):
            #  ① 세운 손목 그대로 곧장 위로  ② 위로 올리며 손목을 원래 각도로  ③ 2 cm 곧장 위 → 나머지는 손목 되돌리며
            done_exit = False
            q_now = q_drop if a.check_only else n.cur('left')
            q_left = q_now
            R_drop, R_orig = q2R(ph.orientation), q2R(oh_orig)
            p_d = np.array([ph.position.x, ph.position.y, ph.position.z])
            upv = np.array([0.0, 0.0, a.exit_up_cm / 100])
            cands = [(f'{a.exit_up_cm:.0f} cm 곧장 위 (손목 그대로)', [(R_drop, upv)]),
                     (f'{a.exit_up_cm:.0f} cm 위 (올리며 손목 원래 각도로)', [(R_orig, upv)]),
                     (f'2 cm 곧장 위 → {a.exit_up_cm - 2:.0f} cm 더 올리며 손목 원래 각도로',
                      [(R_drop, np.array([0, 0, 0.02])), (R_orig, upv)])]
            for desc, segs in cands:
                try:
                    q_s, R_s = q_now, R_drop
                    plan = []
                    for Rt, dp in segs:          # 먼저 전부 계산·검사 (check-only 처럼) → 통과하면 실행
                        saved = a.check_only
                        a.check_only = True
                        try:
                            q_e = n.line_move('left', q_s, Rt, p_d + dp, '왼팔 빼기', R0=R_s)
                        finally:
                            a.check_only = saved
                        plan.append((q_s, R_s, Rt, p_d + dp))
                        q_s, R_s = q_e, Rt
                    log(f'왼팔 빼기: {desc}')
                    for qs, Rs_, Rt, pt in plan:
                        n.line_move('left', qs, Rt, pt, '왼팔 위로 빼기', vel=float(a.exit_vel), R0=Rs_)
                    done_exit = True
                    q_left = q_s
                    break
                except RuntimeError as e:
                    log(f'  빼기 후보 [{desc}] 안 됨: {str(e)[:100]}')
            if not done_exit:
                raise RuntimeError('왼팔을 안전하게 뺄 경로가 없음 — 그리퍼 열린 채 멈춤. 손으로 확인 후 oa_go 등으로 복귀')
        else:
            n.must(f'왼팔 → {exit_pose}', skill='joint', arm='left', pose=exit_pose, vel=float(a.exit_vel))
        # 3b 트레이 흔들기
        if a.jiggle_cm > 0 and not a.check_only:
            amt = f'±{a.jiggle_deg}° 기울기' if a.jiggle_mode == 'rot' else f'±{a.jiggle_cm} cm'
            log(f'오른팔 트레이 흔들기 {amt}, 축 {a.jiggle_rot_axis if a.jiggle_mode == "rot" else a.jiggle_axes}, {a.jiggle_n}회')
            try:
                n.jiggle('right')
            except RuntimeError as e:
                log(f'  흔들기 건너뜀: {e}')
            log('  흔들기 끝')
        # 3c 오른팔 트레이 → cart_above (몸 쪽 경유점, 수평 유지) + 4 왼팔 복귀 — 기본은 두 팔 동시에
        r_plan = None
        if a.cart:
            pzc = yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml'))).get(a.cart)
            if not pzc or pzc.get('arm', 'right') != 'right':
                log(f'  {a.cart} 자세 없음 → 트레이 이동 건너뜀')
            else:
                r_plan = n.plan_level('right', np.array(pzc['positions'][:7], dtype=float), f'오른팔 트레이 → {a.cart} (수평 유지)')
        l_plan = None
        if not a.no_return:
            try:
                q_left
            except NameError:
                q_left = n.cur('left')
            if not a.check_only:
                q_left = n.cur('left')
            q_start = np.array(yaml.safe_load(open(os.path.expanduser('~/openarm_poses.yaml')))['left_start']['positions'][:7])
            o_start = n.fk_pose('left', q_start).orientation
            p0 = n.fk_pose('left', q_left)
            ax, sg = a.left_out_dir[-1], (-1.0 if a.left_out_dir.startswith('-') else 1.0)
            cands = []
            if a.left_out_cm > 0:
                for cm in (a.left_out_cm, a.left_out_cm * 0.5):
                    for oname, ori in (('left_start 손목 방향', o_start), ('지금 손목 방향', p0.orientation)):
                        cands.append((f'바깥({a.left_out_dir}) {cm:.0f} cm·위 {a.left_out_up_cm:.0f} cm, {oname}', cm, ori))
            way = None
            for desc, cm, ori in cands:
                w = Pose()
                w.orientation = ori
                w.position.x, w.position.y = p0.position.x, p0.position.y
                w.position.z = p0.position.z + a.left_out_up_cm / 100
                setattr(w.position, ax, getattr(w.position, ax) + sg * cm / 100)
                try:
                    q_out = n.ik('left', w, q_left)
                    if np.max(np.abs(q_out - q_left)) > math.radians(70):
                        raise RuntimeError('IK 해가 튐')
                    for k in range(1, 13):
                        n.check('left', q_left + (q_out - q_left) * k / 12, f'{desc} {k}/12', start=q_left if k < 12 else None)
                    for k in range(1, 13):
                        n.check('left', q_out + (q_start - q_out) * k / 12, f'{desc} → left_start {k}/12', start=q_out if k < 12 else None)
                except RuntimeError as e:
                    log(f'  복귀 후보 [{desc}] 안 됨: {str(e)[:90]}')
                    continue
                way, wdesc = q_out, desc
                break
            if way is None:
                log('왼팔 비켜나기 후보 모두 안 됨 → left_start 로 바로 (안전 검사 후)')
                for k in range(1, 13):
                    n.check('left', q_left + (q_start - q_left) * k / 12, f'왼팔 → left_start {k}/12', start=q_left if k < 12 else None)
            else:
                log(f'왼팔 복귀: {wdesc} → left_start')
            # 한 궤적으로 (비켜나기 → left_start, 중간에 안 멈춤), 구간마다 smoothstep
            lp, lt, t, qa = [], [], 0.0, q_left
            for qb in ([way, q_start] if way is not None else [q_start]):
                Tseg = max(1.5, float(np.max(np.abs(qb - qa))) / 0.4)
                for k in range(1, 16):
                    u = k / 15
                    lp.append(qa + (qb - qa) * (u * u * (3 - 2 * u)))
                    lt.append(t + Tseg * u)
                t += Tseg
                qa = qb
            l_plan = (q_left, lp, lt)
        stage('to_cart', 0.8)
        together = r_plan is not None and l_plan is not None and a.left_with_cart
        if together:
            d = max(0.0, a.left_delay)
            lts = [t + d for t in l_plan[2]]
            n.check_both([('right', r_plan[3], r_plan[0], r_plan[1]), ('left', l_plan[0], l_plan[1], lts)], '트레이 이동 + 왼팔 복귀')
            log(f'두 팔 동시: 오른팔 {r_plan[1][-1]:.1f}s, 왼팔 {lts[-1]:.1f}s (왼팔 {d:.1f}s 늦게 출발) — 두 팔 같이 충돌 검사 OK')
        if a.check_only:
            log('  [check-only] 트레이 이동·왼팔 복귀 안전 OK (안 움직임)')
        elif together:
            n.send_many([('right', [q + r_plan[2] for q in r_plan[0]], r_plan[1]),
                         ('left', [l_plan[0]] + l_plan[1], [d] + lts)])
            n.settle('right', r_plan[0][-1], r_plan[2], a.cart)
            log('  두 팔 도착')
        else:
            if r_plan is not None:
                n.send_many([('right', [q + r_plan[2] for q in r_plan[0]], r_plan[1])])
                n.settle('right', r_plan[0][-1], r_plan[2], a.cart)
                log('  트레이 도착')
            if l_plan is not None:
                n.send_many([('left', l_plan[1], l_plan[2])])
                log('  left_start 도착')
        log(f'끝 ({time.time() - t0:.1f}s). 오른팔은 트레이 든 채 {a.cart or "right_receive"}')
        stage('at_cart', 1.0)
    except (RuntimeError, KeyboardInterrupt) as ex:
        log(f'중단: {ex}')
        if pol_gh is not None:
            try:
                n.wait(pol_gh.cancel_goal_async(), 3.0)
            except Exception:
                pass
        if tray is not None and tray.poll() is None:
            tray.terminate()
        sys.exit(1)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
