#!/usr/bin/env python3
"""OMX 셀 추론: 양팔 결합(bi) 정책 → 완성품 꽂기(place) 정책 (ROS 2 Jazzy, 시스템 파이썬 3.12)

녹화할 때와 같은 환경: 팔로워 96(왼)/97(오) 런치만 켜면 됨 (리더 불필요).
정책은 il_venv 의 omx_policy_server.py 가 돌리고, 이 프로그램은 카메라·관절을 보내고 행동을 받아 팔로워로 30 Hz 전송.

  터미널 A (il_venv):  python omx_policy_server.py --bi ~/ckpt/bi_100000 --place ~/ckpt/place_100000
  터미널 B (jazzy):    python3 omx_cell_infer.py --cam-top /dev/video4 --cam-left-wrist /dev/video2 --cam-right-wrist /dev/video6

한 사이클
  1) 양팔 그리퍼 열고 준비 자세 (오른팔 먼저, IK)
  2) 왼팔에 소켓 넣고 Enter → 쥐기,  오른팔에 플러그 넣고 Enter → 쥐기
  3) 3초 → [bi 정책] 양팔 결합 → 오른팔 완성품 들고 중간 자리, 왼팔 놓고 아래로
       → 키: 다음 단계  ← 중단  space 일시정지  o 왼팔 놓기 강제 허용
  4) [place 정책] 오른팔이 첫 번째 빈 칸에 꽂고 놓기 → 키: 끝
  5) 준비 자세로 복귀 → 2) 로

안전장치 (정책과 별도로 규칙으로)
  - 시작 1초 동안 현재 자세 → 정책 출력으로 천천히 섞기
  - 한 프레임 관절 변화 제한 (--max-step)
  - 그리퍼: 쥔 위치보다 더 깊게 누르지 않음 (녹화 때와 같은 하한)
  - 왼팔 놓기: 규칙이 결정. 두 손끝 상대 위치가 녹화 때 '놓은 순간' 값 ±5 mm 에 0.2 s 머물면 왼팔 열기
  - 오른팔: 소켓 근처에서는 왼팔이 놓고 0.6 s 지날 때까지 위로 못 감 → 놓기 전에 빼버리는 것 방지
  - 매 실행 infer_logs/bi_*.csv 에 두 손끝 상대 위치 기록 (기준 맞추기용)
  - 두 팔 링크(손가락 제외) 중심선 거리 < --min-dist 이면 즉시 정지
"""
import argparse
import json
import math
import os
import sys
import time
from multiprocessing.connection import Client

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import omx_bi_record as B          # noqa: E402  (ArmIO, Cam, Keys, ready_poses, 경로 함수)
L, R = B.L, B.R
JOINTS = B.JOINTS
T_RIGHT = np.array([0.0, -0.226, 0.0])            # 오른팔 베이스 위치 (왼팔 기준), 두 베이스 나란하다고 가정


# ---------------------------------------------------------------- 정책 서버 통신
class PolicyClient:
    def __init__(self, port):
        self.c = Client(('127.0.0.1', port), authkey=b'omx')

    def _req(self, head, arrays=None):
        arrays = arrays or {}
        head = dict(head)
        head['arrays'] = {k: [list(v.shape), str(v.dtype)] for k, v in arrays.items()}
        hb = json.dumps(head).encode()
        self.c.send_bytes(len(hb).to_bytes(4, 'little') + hb + b''.join(np.ascontiguousarray(v).tobytes() for v in arrays.values()))
        return json.loads(self.c.recv_bytes().decode())

    def info(self):
        return self._req({'cmd': 'info'})

    def reset(self, name):
        return self._req({'cmd': 'reset', 'policy': name})

    def act(self, name, obs, task, insert=False):
        r = self._req({'cmd': 'act', 'policy': name, 'task': task, 'insert': insert}, obs)
        if 'error' in r:
            raise RuntimeError(r['error'])
        return np.array(r['action'], float), r.get('ms', 0.0), r.get('insert_p')


# ---------------------------------------------------------------- 관측 만들기 (학습 때와 같은 자르기·크기)
def prep_image(key, frame_bgr, shape, crop_top):
    import cv2
    _, h, w = shape
    img = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    H, W = img.shape[:2]
    if (h, w) == (H, W):
        return img
    if key.endswith('top') and crop_top and (w, h) == (crop_top[2], crop_top[3]):
        x, y, cw, ch = crop_top
        return np.ascontiguousarray(img[y:y + ch, x:x + cw])
    return cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)


def chain_points(q, base=np.zeros(3)):
    """링크 중심선 점 (손가락·손끝 제외) — 두 팔 거리 감시용"""
    pts, Rm, p, prev = [], np.eye(3), np.zeros(3), np.zeros(3)
    for (xyz, ax), aa in zip(L.CHAIN, q):
        p = p + Rm @ np.array(xyz)
        Rm = Rm @ L._rot(ax, aa)
        for u in np.linspace(0, 1, 6):
            pts.append(prev + (p - prev) * u + base)
        prev = p.copy()
    return np.array(pts)


def shift_right_tip(q_raw, dp, iters=3):
    """오른팔 손끝을 dp (m, 공유 좌표 = 오른팔 베이스 좌표와 같은 방향) 만큼 옮긴 관절값.
    관절 1~4 만 조금 바꾸고 손목 회전(5)은 그대로, 공구 방향도 유지 (감쇠 최소제곱 몇 번)."""
    q = R.to_model(np.asarray(q_raw[:5], float)).copy()
    p0, x0 = R.fk(q)
    tgt = p0 + dp
    for _ in range(iters):
        p, x = R.fk(q)
        e = np.concatenate([tgt - p, 0.05 * (x0 - x)])
        if np.linalg.norm(e[:3]) < 1e-4:
            break
        J = np.zeros((6, 4))
        for j in range(4):
            dq = np.zeros(5); dq[j] = 1e-5
            p2, x2 = R.fk(q + dq)
            J[:3, j] = (p2 - p) / 1e-5
            J[3:, j] = 0.05 * (x2 - x) / 1e-5
        q[:4] += J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), e)
    out = np.array(q_raw, float).copy()
    out[:5] = R.to_raw(q)
    return out


def right_finger_axis(q_raw, inward=True):
    """오른팔 손가락이 벌어지는 방향의 수평 단위벡터.
    inward=True: 안쪽(오른팔 베이스 쪽)을 + 로 / False: 그리퍼에 붙은 방향 그대로 (link5 +y, 손가락 기준으로 항상 같은 쪽)"""
    Rm = np.eye(3)
    for (xyz, axis), ang in zip(L.CHAIN, R.to_model(np.asarray(q_raw[:5], float))):
        Rm = Rm @ L._rot(axis, ang)
    ax = Rm[:, 1].copy()
    ax[2] = 0.0                                               # 수평 성분만
    ax /= max(np.linalg.norm(ax), 1e-9)
    p = R.fk(R.to_model(np.asarray(q_raw[:5], float)))[0]
    if inward and np.dot(ax[:2], -p[:2]) < 0:                 # + 는 항상 안쪽 (오른팔 베이스 쪽)
        ax = -ax
    return ax


def arm_distance(q_left_raw, q_right_raw):
    A = chain_points(np.asarray(q_left_raw, float))
    Bp = chain_points(R.to_model(q_right_raw), T_RIGHT)
    d = np.linalg.norm(A[:, None, :] - Bp[None, :, :], axis=2)
    return float(d.min())


def insert_ref_from_episodes(ep_dir):
    """녹화 에피소드에서 '왼팔이 놓기 시작한 순간'의 (오른팔 손끝 - 왼팔 손끝) 을 모음.
    티칭 M_hold / M_insert 는 다른 때 찍어서 실제 결합 높이와 24 mm 나 차이 남 → 실제 시연 값을 기준으로"""
    out = []
    for d in sorted(os.listdir(ep_dir)):
        f, mf = os.path.join(ep_dir, d, 'data.npz'), os.path.join(ep_dir, d, 'meta.json')
        if not (os.path.exists(f) and os.path.exists(mf)):
            continue
        if not json.load(open(mf)).get('success'):
            continue
        z = np.load(f)
        S, A = z['state'], z['action']
        if S.shape[1] != 12:
            continue
        g0 = A[0, 5]
        idx = np.where(A[:, 5] > g0 + 0.05)[0]
        if len(idx) == 0:
            continue
        i = max(0, int(idx[0]) - 2)                    # 열기 직전 (꽂고 멈춘 상태)
        pL = L.fk(S[i, :5])[0]
        pR = R.fk(R.to_model(S[i, 6:11]))[0] + T_RIGHT
        out.append(pR - pL)
    return np.array(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--teach-left', default='teach_left.yaml')
    ap.add_argument('--teach-right', default='teach_right.yaml')
    ap.add_argument('--port', type=int, default=6000)
    ap.add_argument('--stages', nargs='+', default=['bi', 'place'], choices=['bi', 'place'],
                    help='bi place (기본: 이어서) / place 만: 완성품 꽂기 시험 (오른팔만, 결과 기록)')
    ap.add_argument('--place-start', type=float, nargs=5, default=[-0.82826, -0.44567, 0.06392, -1.34578, -0.72133],
                    help='place 시험 시작 자세 (녹화 때와 같은 값)')
    ap.add_argument('--order', type=int, nargs='+', default=[1, 2, 3, 4, 5], help='place 시험: 채우는 순서 (녹화 때와 같게)')
    ap.add_argument('--gap-frac', type=float, default=0.3, help='place 시험: 중간 빈 칸 배치 비율')
    ap.add_argument('--dom-left', type=int, default=96)
    ap.add_argument('--dom-right', type=int, default=97)
    ap.add_argument('--dom-left-leader', type=int, default=98)
    ap.add_argument('--dom-right-leader', type=int, default=99)
    ap.add_argument('--js-topic', default='/joint_states')
    ap.add_argument('--action', default='/arm_controller/follow_joint_trajectory')
    ap.add_argument('--leader-topic', default='/leader/joint_trajectory')
    ap.add_argument('--cmd-topic', default='/leader/joint_trajectory', help='팔로워가 받는 명령 토픽')
    ap.add_argument('--cam-top', default='/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._HCAM01Q_SN0001-video-index0')
    ap.add_argument('--cam-left-wrist', default='/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.4:1.0-video-index0')
    ap.add_argument('--cam-right-wrist', default='/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.1:1.0-video-index0')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--exposure', type=float, default=None)
    ap.add_argument('--crop-top', type=int, nargs=4, default=[30, 0, 610, 296], help='bi 정책 탑캠 자르기 (학습 때와 같게, bi_v4: 30 0 610 296)')
    ap.add_argument('--crop-place', type=int, nargs=4, default=[0, 0, 348, 320], help='place 정책 탑캠 자르기 (place_v4c: 0 0 348 320)')
    ap.add_argument('--place-mode', choices=['near', 'policy'], default='near',
                    help='near: 결합 뒤 IK 로 목표 칸 위(녹화 --place-near 와 같은 자리)까지 → 정책이 꽂기 (place_v4c) / policy: 예전 방식')
    ap.add_argument('--near-clear', type=float, default=0.015, help='near: 들고 있는 완성품 바닥을 옆 칸 윗면보다 이만큼 위로 (녹화와 같게)')
    ap.add_argument('--place-transit-z', type=float, default=0.165, help='near: 완성품 들고 이동 높이 (녹화와 같게)')
    ap.add_argument('--place-r-in', type=float, default=0.135, help='near: 완성품 들고 돌아가는 원 반지름 (녹화와 같게)')
    ap.add_argument('--place-zone-margin', type=float, default=0.008, help='near: 완성품 트레이 영역 여유 (m)')
    ap.add_argument('--ready-dth-l', type=float, default=12.0)
    ap.add_argument('--ready-dth-r', type=float, default=-35.0)
    ap.add_argument('--product-zone', action='store_true')
    ap.add_argument('--g-open-l', type=float, default=0.28)
    ap.add_argument('--g-open-r', type=float, default=0.88, help='새 오른팔(2026-12): 평소 열림 0.69, 쥔 값 0.13')
    ap.add_argument('--g-close', type=float, default=0.0)
    ap.add_argument('--g-close-l', type=float, default=0.0, help='왼팔 쥐기 목표 (패드에 맞춤)')
    ap.add_argument('--g-close-r', type=float, default=0.0, help='오른팔 쥐기 목표: 새 오른팔 쥔 값 약 0.13, 빈손 닿음 약 -0.03')
    ap.add_argument('--g-min-l', type=float, default=None, help='왼팔 그리퍼 절대 하한 (빈손 닫힘 보호)')
    ap.add_argument('--g-min-r', type=float, default=0.0, help='오른팔 그리퍼 절대 하한 (빈손 패드 닿음 -0.03 보다 덜)')
    ap.add_argument('--squeeze', type=float, default=0.03)
    ap.add_argument('--left-via-home', action='store_true', help='왼팔 복귀를 예전처럼 홈 → 1축 → ready_L 로')
    ap.add_argument('--home-l', type=float, nargs=5, default=[0.0, -1.55, 1.45, 1.45, 0.0])
    ap.add_argument('--ramp', type=float, default=1.0, help='정책 시작 때 현재 자세 → 정책 출력으로 섞는 시간 (s)')
    ap.add_argument('--right-shift', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'Z'),
                    help='결합 때 오른팔 손끝 목표 보정 (mm, +Y = 왼팔 쪽, -Y = 왼팔에서 멀어짐)')
    ap.add_argument('--auto-pick', action='store_true',
                    help='탑캠으로 칸 판정 → 왼팔 소켓·오른팔 플러그를 IK 로 집어 준비 자세로 → 결합 → 완성품 (손으로 안 넣음)')
    ap.add_argument('--slots-cfg', default='slots_cam.yaml', help='auto-pick: omx_slot_cam 칸 설정')
    ap.add_argument('--pick-sequential', action='store_true', help='auto-pick: 두 팔을 차례로 집기 (기본: 경로가 안전하면 동시에)')
    ap.add_argument('--g-miss-l', type=float, default=0.06, help='auto-pick: 왼팔 쥐었을 때 닿은 값이 이보다 작으면 헛잡음')
    ap.add_argument('--g-miss-r', type=float, default=0.05, help='auto-pick: 오른팔 쥐었을 때 닿은 값이 이보다 작으면 헛잡음 (새 오른팔 쥔 0.13 / 빈손 -0.03)')
    ap.add_argument('--grip-dz-l', type=float, default=0.0, help='auto-pick: 왼팔 소켓 쥐는 높이 보정 (m, +면 위로)')
    ap.add_argument('--no-sag-comp', dest='sag_comp', action='store_false', help='auto-pick: 처짐 보정 끄기')
    ap.add_argument('--sag-gain', type=float, default=0.8, help='auto-pick: 처짐 보정 반영 비율')
    ap.add_argument('--socket-z', default='75',
                    help='auto-pick: 소켓 쥐는 높이. 숫자 = 그 높이 mm (기본 75) / median / mean / teach = 칸마다 티칭 그대로')
    ap.add_argument('--socket-slot-dz', type=float, nargs=5, default=[0.0, 0.0, 2.0, 0.0, 0.0],
                    help='auto-pick: 소켓 칸별 쥐는 높이 추가 보정 (mm, + 위로). 기본: 3번만 +2')
    ap.add_argument('--socket-slot-dr', type=float, nargs=5, default=[0.0, 0.0, 0.0, 0.0, 0.0],
                    help='auto-pick: 소켓 칸별 깊이 보정 (mm, + 더 깊이). 기본: 3·4번 +1')
    ap.add_argument('--plug-z', default='teach',
                    help='auto-pick: 플러그 쥐는 높이. teach = 칸마다 티칭 그대로 (기본, 새 오른팔) / 숫자 = 그 높이 mm / mean = 티칭 평균')
    ap.add_argument('--plug-dz', type=float, default=-3.0,
                    help='auto-pick: 플러그 쥐는 높이 추가 보정 (mm, + 위로). 기본 -3 (티칭값보다 3 mm 아래)')
    ap.add_argument('--ik-fast', type=float, default=2.2,
                    help='공중 이동(원호·이동 높이·관절 이동) 속도 배율. 닿는 구간(집기·꽂기 직선)은 --ik-speed. 예전과 같게: --ik-fast 1.5')
    ap.add_argument('--no-smooth', dest='smooth_traj', action='store_false', help='IK 궤적에 속도값 안 넣기 (예전 방식)')
    ap.add_argument('--slow-grip', dest='grip_fast', action='store_false', help='그리퍼 대기 예전처럼 길게, 이동 중 열기 안 함')
    ap.add_argument('--no-merge-ik', dest='merge_ik', action='store_false', help='오른팔 집기: 위로 이동과 내려가기를 따로 (예전 방식)')
    ap.add_argument('--ik-speed', type=float, default=1.5,
                    help='IK 동작 속도 배율 (집기·준비 자세 복귀·완성품 내려놓기). 1 = 예전 속도')
    ap.add_argument('--pick-order', type=int, nargs='+', default=[1, 2, 3, 4, 5], help='auto-pick: 집는 칸 순서')
    ap.add_argument('--place-shift', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'Z'),
                    help='완성품 꽂기 때 오른팔 손끝 목표 보정 (mm, +Z = 위로)')
    ap.add_argument('--place-finger-shift', type=float, default=0.0,
                    help='완성품 꽂기 때 손끝을 손가락 벌어지는 방향 중 안쪽(오른팔 베이스 쪽)으로 옮김 (mm, - 면 바깥쪽)')
    ap.add_argument('--smooth-place', type=float, default=0.0,
                    help='완성품 단계 관절 명령 평활 (0~1, 새 값 비율. 작을수록 부드럽고 느림, 1 = 끔)')
    ap.add_argument('--smooth-bi', type=float, default=1.0, help='결합 단계 관절 명령 평활 (기본 끔)')
    ap.add_argument('--no-auto-next', dest='auto_next', action='store_false',
                    help='단계 끝을 → 키로만 (기본: 왼팔 놓은 뒤 / 완성품 놓은 뒤 팔이 멈추면 자동으로 다음)')
    ap.add_argument('--bi-done-lift', type=float, default=0.010,
                    help='결합 끝: 왼팔이 연 뒤 오른팔이 꽂은 높이에서 이만큼(m) 올라가면 바로 다음 단계 (0 이면 예전처럼 멈출 때까지 대기)')
    ap.add_argument('--no-policy-gate', dest='policy_gate', action='store_false',
                    help='release policy: 정책이 왼팔을 열려 할 때 손끝 위치 검사(꽂힌 자리 ±insert-z-tol/xy-tol) 없이 바로 열기')
    ap.add_argument('--bi-cut', choices=['release', 'policy'], default='release',
                    help='결합 끝: release = 왼팔이 열리면 바로 정책 끊고 IK 가 오른팔을 한 번에 빼고(위로→칸) 왼팔은 오른팔이 '
                         '--bi-clear 만큼 올라간 뒤 비킴 / policy = 정책이 오른팔 들기·왼팔 비키기까지 한 뒤 끝 (예전)')
    ap.add_argument('--bi-lift-wait', type=float, default=0.025, help='release: 오른팔이 이만큼(m) 올라간 뒤에 왼팔이 움직이기 시작')
    ap.add_argument('--bi-clear', type=float, default=0.030, help='release: 왼팔이 연 자리에서 높이 그대로 공구 축 뒤로 이만큼(m) 빼서 손가락에서 소켓을 빼고 (오른팔이 위로 빠지는 동안 동시에) ready_L 거쳐 다음 일')
    ap.add_argument('--bi-done-left', type=float, default=0.030,
                    help='결합 끝: 왼팔 손끝이 놓은 자리에서 이만큼(m) 비켜났을 때부터 (녹화 시나리오: 놓기 → 오른팔 들기 → 왼팔 왼쪽으로)')
    ap.add_argument('--place-done-open', type=float, default=0.2,
                    help='놓기 끝: 정책이 연 뒤 오른팔 그리퍼 측정값이 쥔 값보다 이만큼 열리면 바로 다음 (0 이면 예전처럼 멈출 때까지 대기)')
    ap.add_argument('--carry-margin', type=float, default=0.025, help='완성품 든 오른팔과 왼팔 동시 이동 검사: min_dist 에 더하는 여유 (m, 완성품이 그리퍼 아래로 나온 만큼)')
    ap.add_argument('--plug-slow-zone', type=float, default=0.025,
                    help='오른팔 플러그: 쥐는 점 위 이 높이(m)까지는 빠르게(mid) 내려가고, 마지막 구간만 느리게. 들 때도 처음 이만큼만 느리게 (0 = 예전처럼 전부 느리게)')
    ap.add_argument('--no-hop', dest='hop', action='store_false',
                    help='오른팔 플러그 집기: 예전처럼 매번 이동 높이까지 올라가 안쪽 원으로 돌아가기 (기본: 트레이 영역 검사 통과하면 낮게 바로 관절 이동)')
    ap.add_argument('--hop-up', type=float, default=0.05, help='hop: 플러그 위 이 높이(m)에서 관절 이동 시작/끝 (이동 높이 대신)')
    ap.add_argument('--hop-lift', type=float, default=0.04, help='hop: 출발점이 낮으면(놓은 자리 등) 먼저 수직으로 이만큼(m) 올라가기')
    ap.add_argument('--no-pipeline', dest='pipeline', action='store_false',
                    help='auto-pick: 사이클을 겹치지 않음 (기본: 오른팔이 완성품 놓는 동안 왼팔이 다음 소켓을 미리 쥐고, '
                         '오른팔은 놓은 자리에서 준비 자세를 안 거치고 바로 다음 플러그로)')
    ap.add_argument('--no-place-parallel', dest='place_parallel', action='store_false',
                    help='near: 왼팔 비키기와 오른팔 이동을 차례로 (기본: 거리 검사 후 동시에)')
    ap.add_argument('--record-top', default=None, metavar='DIR',
                    help='탑캠만 원본 크기(640x480, 30fps)로 mp4 녹화 + 단계 표시 (예: videos_top). --record-top-set 사이클을 한 파일로')
    ap.add_argument('--record-top-set', type=int, default=5, help='탑캠 녹화: 이 사이클 수를 한 파일로 (기본 5 = 트레이 한 세트)')
    ap.add_argument('--after-min', type=float, default=1.5, help='자동 다음: 놓은 뒤 최소 대기 (s)')
    ap.add_argument('--after-max', type=float, default=5.0, help='자동 다음: 놓은 뒤 최대 대기 (s)')
    ap.add_argument('--still-rad', type=float, default=0.004, help='자동 다음: 프레임당 관절 변화가 이보다 작으면 멈춤')
    ap.add_argument('--no-place-takeover', dest='place_takeover', action='store_false',
                    help='완성품: 끝까지 정책만 (기본: 칸 높이 근처에서 정책을 멈추고 IK 로 목표 칸에 정확히 내려놓기)')
    ap.add_argument('--place-ref', default='episodes_place', help='완성품 칸 위치: 녹화 때 칸마다 놓은 자리 (omx_tray_align 과 같은 계산)')
    ap.add_argument('--takeover-dz', type=float, default=0.05, help='넘겨받는 높이: 녹화 때 놓은 높이보다 이만큼 위로 내려오면 (m)')
    ap.add_argument('--takeover-r', type=float, default=0.03, help='목표 칸에서 수평으로 이 안에 들어왔을 때만 넘겨받음 (m)')
    ap.add_argument('--place-dz', type=float, default=0.002, help='IK 내려놓기: 녹화 때 놓은 높이보다 이만큼 위에서 놓기 (m)')
    ap.add_argument('--record-video', default=None, metavar='DIR',
                    help='카메라 3대를 이어 붙여 사이클마다 mp4 로 녹화 (예: videos)')
    ap.add_argument('--grip-offset', type=float, default=0.0,
                    help='오른팔 그리퍼 안에서 부품이 치우친 양 (mm, 손가락 방향 = link5 +y). IK 넘겨받는 구간(결합 꽂기·완성품 놓기)의 '
                         '목표에서 이만큼 반대로 옮김. 정책이 안 도는 구간이라 무마되지 않음. 방향이 반대면 부호 바꾸기')
    ap.add_argument('--no-insert-takeover', dest='insert_takeover', action='store_false',
                    help='결합: 끝까지 정책 (기본: 플러그가 소켓 바로 위에 오면 오른팔을 IK 로 넘겨받아 수직으로 꽂기)')
    ap.add_argument('--ins-takeover-r', type=float, default=0.012, help='결합 넘겨받기: 결합 위치에서 수평 이 안 (m)')
    ap.add_argument('--ins-takeover-z', type=float, default=0.025, help='결합 넘겨받기: 결합 높이보다 이만큼 위 아래로 내려오면 (m)')
    ap.add_argument('--ins-above', type=float, default=0.008, help='결합 IK: 꽂기 시작점 (결합 위치 위, m)')
    ap.add_argument('--ins-extra', type=float, default=0.002, help='결합 IK: 녹화 결합 위치보다 더 눌러 넣는 양 (m)')
    ap.add_argument('--ins-speed', type=float, default=0.01, help='결합 IK: 꽂는 속도 (m/s)')
    ap.add_argument('--record', action='store_true',
                    help='녹화 모드: 탑캠 판정 → IK 로 소켓·플러그 집어 준비 자세 → [텔레옵 녹화] 결합 → [텔레옵 녹화] 완성품 → 복귀. '
                         '추론 때와 똑같은 시작 상태로 두 데이터셋을 한 번에 모음 (리더 98/99 런치 필요)')
    ap.add_argument('--rec-bi-out', default='episodes_v3', help='녹화: 결합 에피소드 폴더')
    ap.add_argument('--rec-place-out', default='episodes_place_v3', help='녹화: 완성품 에피소드 폴더')
    ap.add_argument('--rec-solo', action='store_true',
                    help='혼자 녹화 (--record 와 같이): IK 로 둘 다 집기 → 녹화 시작과 함께 왼팔이 IK 로 M 까지 → '
                         '오른팔만 텔레옵(상대)으로 꽂기 → o/Enter 로 왼팔 놓기 → → 저장. 완성품 녹화는 안 함 (리더는 오른팔 99 만)')
    ap.add_argument('--rec-teleop', choices=['rel', 'abs'], default='rel',
                    help='녹화 텔레옵: rel = 연결 순간 리더·팔로워 차이를 유지 (리더를 정확히 안 맞춰도 됨, 기본) / abs = 리더 자세 그대로')
    ap.add_argument('--rec-no-place', action='store_true', help='녹화: 결합만 찍고 완성품 녹화는 건너뛰기')
    ap.add_argument('--solo-left-t', type=float, default=1.5, help='혼자 녹화: 왼팔 ready_L → M 이동 시간 (s, 추론 때도 같게)')
    ap.add_argument('--solo-ramp', type=float, default=0.3, help='혼자 녹화: 오른팔 텔레옵 연결 후 섞는 시간 (s)')
    ap.add_argument('--solo-match-deg', type=float, default=35.0, help='혼자 녹화: 리더 연결 조건 관절 차이 (deg, 상대 텔레옵)')
    ap.add_argument('--solo-m-drop', type=float, default=0.045, help='혼자 녹화: 왼팔 놓은 뒤 아래로 빠지는 거리 (m)')
    ap.add_argument('--match-deg', type=float, default=20.0, help='녹화: 리더·팔로워 관절 차이가 이 안이면 연결 (deg)')
    ap.add_argument('--match-grip', type=float, default=0.05)
    ap.add_argument('--tele-ramp', type=float, default=1.5, help='녹화: 연결 후 리더 자세까지 천천히 따라가는 시간 (s)')
    ap.add_argument('--max-age', type=float, default=0.1)
    ap.add_argument('--max-age-leader', type=float, default=0.15)
    ap.add_argument('--max-step', type=float, default=0.08, help='한 프레임 관절 변화 한도 (rad)')
    ap.add_argument('--resume-ramp', type=float, default=1.5, help='멈췄던 오른팔이 다시 정책을 따라갈 때 섞는 시간 (s)')
    ap.add_argument('--no-left-hold', action='store_true', help='결합 확인 전 왼팔 대기(안 놓고 안 내려감) 끄기')
    ap.add_argument('--no-right-hold', action='store_true', help='왼팔이 쥐고 있을 때 오른팔 상승 막기 끄기')
    ap.add_argument('--engage-xy', type=float, default=0.012, help='오른팔 상승을 막는 범위: 수평 (m)')
    ap.add_argument('--engage-z', type=float, default=0.012, help='오른팔 상승을 막는 범위: 꽂힌 높이보다 이만큼 위까지 (m)')
    ap.add_argument('--release', choices=['auto', 'vision', 'manual', 'fk', 'policy'], default='auto',
                    help='왼팔 놓기 판단. auto: 서버에 꽂힘 분류기가 있으면 vision, 없으면 manual(o 키) / '
                         'fk: 두 손끝 상대 위치 (손으로 쥔 높이가 매번 달라 부정확) / policy: 정책 그리퍼 값')
    ap.add_argument('--insert-thr', type=float, default=None, help='꽂힘 확률 임계값 (기본: 학습 때 정한 값)')
    ap.add_argument('--block-p', type=float, default=0.3, help='vision: 꽂힘 확률이 이 이상이면 오른팔 상승 막기')
    ap.add_argument('--min-dist', type=float, default=0.045, help='두 팔 링크 중심선 최소 거리 (m), 가까워지면 정지')
    ap.add_argument('--insert-ref-from', default='episodes_v3', help='결합 기준을 녹화 에피소드에서 계산 (없으면 티칭값). 새 팔(2026-12) bi_v4 녹화 폴더')
    ap.add_argument('--insert-z-tol', type=float, default=0.005, help='왼팔 놓기 허용: 꽂힌 높이 오차 (m)')
    ap.add_argument('--insert-xy-tol', type=float, default=0.008, help='왼팔 놓기 허용: 수평 오차 (m)')
    ap.add_argument('--insert-hold', type=int, default=6, help='이 프레임 수 동안 연속으로 꽂힘 상태여야 놓기 허용')
    ap.add_argument('--max-time', type=float, default=25.0, help='한 단계 최대 시간 (s)')
    ap.add_argument('--countdown', type=float, default=0.0)
    a = ap.parse_args()
    a.jitter = 0.0

    print('정책 서버 연결...')
    if a.record:                                              # 녹화 모드: 정책 서버 필요 없음 (집기만 IK, 결합·완성품은 텔레옵)
        a.auto_pick, a.stages = True, ['bi', 'place']
        pc, info = None, {}
    else:
        pc = PolicyClient(a.port)
        info = pc.info()
    ins_info = info.pop('_insert', None)
    for k, v in info.items():
        print(f"  {k}: {v['features']} → 행동 {v['act_dim']}")
    if a.release == 'auto':
        a.release = 'vision' if ins_info else 'manual'
    if a.release == 'vision' and not ins_info:
        sys.exit('서버에 꽂힘 분류기가 없음 (omx_policy_server.py --insert-model insert_clf.pt)')
    thr_ins = a.insert_thr if a.insert_thr is not None else (ins_info or {}).get('thr', 0.9)
    print(f"  왼팔 놓기 판단: {a.release}" + (f' (꽂힘 분류기, 임계값 {thr_ins:.2f}, {a.insert_hold} 프레임 연속)' if a.release == 'vision' else
                                        ' (o 키를 누를 때만)' if a.release == 'manual' else ''))
    for st in ([] if a.record else a.stages):
        if st not in info:
            sys.exit(f'서버에 {st} 정책이 없음 (omx_policy_server.py --{st} ...)')

    print('준비 자세 계산...')
    rp = B.ready_poses(a)
    zones = rp['right_P']['zones']
    for z in zones:
        z.occ = [True] * len(z.occ)
    if not a.product_zone:
        zones = [z for z in zones if z.name != '완성품 트레이']
    # 왼팔 놓기 허용 기준: 티칭 M 에서 오른팔 손끝 - 왼팔 손끝 (왼팔 기준 좌표)
    import yaml
    eL = yaml.safe_load(open(a.teach_left))['M_hold']
    qLM = np.array([eL['joints_rad'][j] for j in L.ARM])
    pLM = L.fk(qLM)[0]
    pRM = R.fk(rp['right_P']['m'].q)[0] + T_RIGHT
    E = pRM - pLM
    src = '티칭'
    if a.insert_ref_from and os.path.isdir(a.insert_ref_from):
        Es = insert_ref_from_episodes(a.insert_ref_from)
        if len(Es) >= 3:
            E, src = np.median(Es, axis=0), f'녹화 {len(Es)}개 (왼팔 놓는 순간 중앙값, 흩어짐 {np.round(np.std(Es, axis=0) * 1000, 1)} mm)'
    print(f'  결합 기준: 오른팔 손끝 - 왼팔 손끝 = {np.round(E * 1000, 1)} mm  [{src}]')

    cams = {}
    for name, dev in (('top', a.cam_top), ('left_wrist', a.cam_left_wrist), ('right_wrist', a.cam_right_wrist)):
        if dev and dev != 'none':
            c = B.Cam(name, dev, a.width, a.height, a.fps, a.exposure); c.start(); cams[name] = c
    place_only = a.stages == ['place']
    left = None if place_only else B.ArmIO('왼팔', 'left', a.dom_left, a.dom_left_leader, a)
    right = B.ArmIO('오른팔', 'right', a.dom_right, a.dom_right_leader, a)
    if left is not None:
        left.wait_js()
    right.wait_js()
    time.sleep(0.5)
    print('팔로워 연결 OK' + (' (오른팔만)' if place_only else ''))

    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    def publish(arm, cmd):
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        cmd = np.array(cmd, float)
        if arm.g_min is not None:                             # 빈손일 때 패드끼리 밀어붙이지 않게
            cmd[5] = max(cmd[5], arm.g_min)
        pt.positions = [float(v) for v in cmd]
        msg.points = [pt]                                     # time_from_start 0 = 즉시 (리더와 같은 방식)
        arm.pub.publish(msg)

    home_l = np.array(a.home_l, float)
    tuck_l = home_l.copy(); tuck_l[0] = rp['qL'][0]

    def go_ready(first):
        cur_r = right.wait_js()[:5]
        ok, zn, pt = B.right_path_ok(cur_r, rp['qR_raw'], 0.0, zones)
        if ok:
            right.move(rp['qR_raw'], a.g_open_r, 'ready_R 로', vel=0.6 * a.ik_fast)
        else:
            right.send_points(B.right_route_to(cur_r, rp, rp['qR_raw'], 0.0, zones), '위로 들고 돌아 ready_R 로')
            right.grip(a.g_open_r, '열기')
        left_to_ready(rp['qR_raw'])

    def left_to_ready(other_r):
        """왼팔만 ready_L 로 (other_r: 그동안 멈춰 있는 오른팔 자세, 거리 검사용)"""
        cur_l = left.wait_js()[:5]
        if not a.left_via_home:
            # 바로 ready_L: 관절 직선 경로가 받침대 영역을 안 지나고, 도중에 오른팔과 안 가까워지면
            ok, bad = B.left_path_ok(cur_l, rp['qL'], False)
            dmin = min(arm_distance(cur_l + (rp['qL'] - cur_l) * u, other_r) for u in np.linspace(0, 1, 21))
            if ok and dmin >= a.min_dist:
                left.move(rp['qL'], a.g_open_l, 'ready_L 로 (바로)', vel=0.6 * a.ik_fast)
                return
            print('  (왼팔 바로 못 감: ' + ('받침대 영역' if not ok else f'오른팔과 {dmin * 1000:.0f} mm') + ' → 홈 거쳐서)')
        for tgt, lab in ((home_l, '홈'), (tuck_l, '1축 돌리기'), (rp['qL'], 'ready_L 로')):
            ok, bad = B.left_path_ok(cur_l, tgt, False)
            if not ok and lab != '홈':
                raise RuntimeError(f'왼팔 {lab}: 받침대 영역 {np.round(bad * 1000)} mm')
            left.move(tgt, a.g_open_l, lab, vel=0.6 * a.ik_fast)
            cur_l = tgt

    # ---------------------------------------------------------------- auto-pick (IK 로 집어서 준비 자세로)
    import argparse as _ap
    la = _ap.Namespace(angles=[0] * 5, z_safe=None, grip_dz=0.0, slot_dz=None, grip_dr=0.0, slot_dr=None,
                       approach=0.030, release=0.003, inner_r=0.160, inner_z=0.058, slow_speed=0.030,
                       mid_speed=0.060, fast_vel=0.9, arc_vel=0.8, pull_lift=0.012, ready_dth=a.ready_dth_l,
                       g_miss=0.09)
    for k_ in ('slow_speed', 'mid_speed', 'arc_vel', 'fast_vel'):           # IK 속도 배율: 닿는 구간(slow)은 ik_speed, 공중 이동은 ik_fast
        setattr(la, k_, getattr(la, k_) * (a.ik_speed if k_ == 'slow_speed' else a.ik_fast))
    import contextlib as _cl, io as _io
    with _cl.redirect_stdout(_io.StringIO()):
        l_slots = L.slots_from_teach(a.teach_left, la)
        L.configure_zone(l_slots, la)
    if a.socket_z != 'teach':                                # 소켓 쥐는 높이: 티칭 오차 없애고 다섯 칸 같은 높이로
        zt = [s_.G[2] for s_ in l_slots]
        if a.socket_z == 'median':
            zs_, lab_ = float(np.median(zt)), '중앙값'
        elif a.socket_z == 'mean':
            zs_, lab_ = float(np.mean(zt)), '평균'
        else:
            zs_, lab_ = float(a.socket_z) / 1000.0, '지정값'
        print('소켓 쥐는 높이 → {} {:.1f} mm  (티칭: {})'.format(lab_, zs_ * 1000, ' '.join(f'{z_ * 1000:.1f}' for z_ in zt)))
        for s_ in l_slots:
            s_.G = np.array([s_.G[0], s_.G[1], zs_])
    for k_, s_ in enumerate(l_slots):                        # 쥐는 높이 보정 (받침대 영역은 보정 전 값으로 계산)
        s_.G = s_.G + np.array([0.0, 0.0, a.grip_dz_l + a.socket_slot_dz[k_] / 1000.0])
    if any(a.socket_slot_dz):
        print('  소켓 칸별 높이 보정 (mm): ' + ' '.join(f'{k_ + 1}:{v:+.1f}' for k_, v in enumerate(a.socket_slot_dz) if v))
    for k_, s_ in enumerate(l_slots):                        # 칸별 깊이 보정: 반지름 방향(바깥, +)으로 더 들어가서 쥐기
        s_.G = s_.G + a.socket_slot_dr[k_] / 1000.0 * s_.d
    if any(a.socket_slot_dr):
        print('  소켓 칸별 깊이 보정 (mm): ' + ' '.join(f'{k_ + 1}:{v:+.1f}' for k_, v in enumerate(a.socket_slot_dr) if v))
    qm_left = {'m': qLM}
    ra = rp['right_args']
    for k_ in ('slow_speed', 'mid_speed', 'arc_vel', 'fast_vel'):           # IK 속도 배율 (ready_R 로 돌아가는 경로에도 적용)
        setattr(ra, k_, getattr(ra, k_) * (a.ik_speed if k_ == 'slow_speed' else a.ik_fast))
    RP = rp['right_P']
    if a.plug_z != 'teach' or a.plug_dz:                    # 플러그 쥐는 높이: 티칭 / 고정값 / 평균 + 보정
        zt = [pp.G[2] for pp in RP['plugs']]
        if a.plug_z == 'teach':
            zs, lab_ = list(zt), '티칭'
        elif a.plug_z == 'mean':
            zs, lab_ = [float(np.mean(zt))] * len(zt), '평균'
        else:
            zs, lab_ = [float(a.plug_z) / 1000.0] * len(zt), '지정값'
        zs = [z_ + a.plug_dz / 1000.0 for z_ in zs]
        print('플러그 쥐는 높이 → {} {:+.1f} mm: {}  (티칭: {})'.format(
            lab_, a.plug_dz, ' '.join(f'{z_ * 1000:.1f}' for z_ in zs), ' '.join(f'{z_ * 1000:.1f}' for z_ in zt)))
        for k_, pp in enumerate(RP['plugs']):
            pp.G = np.array([pp.G[0], pp.G[1], zs[k_]])
            try:
                RP['plug_up'][k_] = R.solve_up(pp, ra.transit_z, ra.min_up)
            except RuntimeError as e:
                print(f'  !! {e}')
                RP['plug_up'][k_] = None

    def far_from(other_q, pts, which):
        """경로 점마다 다른 팔(멈춰 있는 자세)과 링크 거리 검사"""
        for q, _ in pts:
            d = arm_distance(q, other_q) if which == 'left' else arm_distance(other_q, q)
            if d < a.min_dist:
                raise RuntimeError(f'{which} 경로가 다른 팔과 {d * 1000:.0f} mm 까지 가까워짐')

    def detect_slots_quiet(n=12):
        import contextlib as _c2, io as _i2
        with _c2.redirect_stdout(_i2.StringIO()):
            return detect_slots(n)

    def detect_slots(n=12):
        """탑캠 프레임 n 장 중앙값으로 그룹별 칸 있음/없음"""
        import omx_slot_cam as SC
        cfg = SC.load_cfg(a.slots_cfg)
        res = {}
        frames = []
        for _ in range(n):
            f = cams['top'].frame if 'top' in cams else None
            if f is not None:
                frames.append(f.copy())
            time.sleep(0.04)
        if not frames:
            raise RuntimeError('탑캠 프레임 없음')
        for g, gc in cfg['groups'].items():
            for k, v in SC.GROUP_DEFAULT.get(g, SC.GROUP_DEFAULT['socket']).items():
                gc.setdefault(k, v)
            sc = np.median(np.array([SC.scores(f, gc) for f in frames]), axis=0)
            res[g] = [bool(x > gc['thresh']) for x in sc]
        print('  탑캠: ' + '  '.join(f'{g} ' + ''.join('●' if o else '○' for o in occ) for g, occ in res.items()))
        return res

    class SagArm:
        """집기용 처짐 보정 (예전 omx_left/right_pickplace 와 같은 방식): 궤적 끝에서 '목표 - 실제' 를 재서 누적,
        다음 궤적부터 그만큼 더해서 보냄 (궤적 동안 서서히 바뀜). 정책 단계에는 안 씀"""
        def __init__(self, arm, tip_z):
            self.arm, self.tip_z = arm, tip_z
            self.bias, self.applied = np.zeros(5), np.zeros(5)
            self.arm_cmd = None

        def begin(self):
            cur = self.arm.arm_cmd if self.arm.arm_cmd is not None else self.arm.wait_js()[:5]
            self.arm_cmd = np.asarray(cur, float) - self.applied      # 계획은 보정 안 된 값으로

        def wait_js(self):
            return self.arm.wait_js()

        def send_points(self, pts, label, settle=False):
            T = sum(dt for _, dt in pts)
            b0, b1 = self.applied, (self.bias if a.sag_comp else np.zeros(5))
            out, t = [], 0.0
            for q, dt in pts:
                t += dt
                out.append((np.asarray(q, float) + b0 + (b1 - b0) * L.minjerk(t / T if T > 0 else 1.0), dt))
            self.arm.send_points(out, label)
            self.applied = b1
            q_nom = np.asarray(pts[-1][0], float)
            self.arm_cmd = q_nom
            time.sleep(0.08 if a.grip_fast else 0.15)
            err = q_nom - self.arm.wait_js()[:5]
            print(f'      처짐 j2 {math.degrees(err[1]):+.1f}° j3 {math.degrees(err[2]):+.1f}° j4 {math.degrees(err[3]):+.1f}°  '
                  f'끝 높이오차 {(self.tip_z(q_nom) - self.tip_z(q_nom - err)) * 1000:+.1f} mm')
            if a.sag_comp:
                self.bias = np.clip(self.bias + a.sag_gain * err, -0.12, 0.12)
                if settle and np.max(np.abs(err)) > math.radians(0.3):
                    self.send_points([(q_nom, 0.6)], f'{label} (처짐 보정)')

        def move(self, q, grip, label, vel=None):
            q = np.asarray(q, float)
            vel = 0.6 * a.ik_fast if vel is None else vel
            T = max(1.0 / a.ik_fast, 1.875 * float(np.max(np.abs(q - self.arm_cmd))) / vel)
            n = max(3, int(round(T / 0.1)))
            self.send_points([(self.arm_cmd + (q - self.arm_cmd) * L.minjerk(k / n), T / n) for k in range(1, n + 1)], label)

        def grip(self, g, label):
            self.arm.grip(g, label)

        def set_grip_target(self, g):
            self.arm.set_grip_target(g)

        def grip_hold(self, g_close, squeeze, label):
            return self.arm.grip_hold(g_close, squeeze, label)

    sag_l = SagArm(left, lambda q: L.fk(q)[0][2]) if left is not None else None
    sag_r = SagArm(right, lambda q: R.fk(R.to_model(q))[0][2])

    class DryArm:
        """집기 경로 미리 계산용: ArmIO 와 같은 함수, 로봇에 안 보내고 관절 점만 모음"""
        def __init__(self, q0):
            self.arm_cmd = np.asarray(q0, float).copy()
            self.pts = [self.arm_cmd.copy()]

        def wait_js(self):
            return np.concatenate([self.arm_cmd, [0.0]])

        def send_points(self, pts, label, settle=False):
            for q, _ in pts:
                self.pts.append(np.asarray(q, float))
            self.arm_cmd = np.asarray(pts[-1][0], float)

        def move(self, q, grip, label, vel=0.6):
            q = np.asarray(q, float)
            for u in np.linspace(0, 1, 11)[1:]:
                self.pts.append(self.arm_cmd + (q - self.arm_cmd) * u)
            self.arm_cmd = q

        def grip(self, g, label):
            pass

        def set_grip_target(self, g):
            pass

        def grip_hold(self, g_close, squeeze, label):
            return 1.0                                        # 미리 계산: 항상 잡았다고 봄

    def left_pick(i, arm, other_q=None):
        s_ = l_slots[i]
        w = L.waypoints(s_, la)
        chk = (lambda pts: far_from(other_q, pts, 'left')) if other_q is not None else (lambda pts: None)
        if a.grip_fast:
            arm.set_grip_target(a.g_open_l)                   # 첫 이동과 함께 열기 (멈춰서 여는 시간 없앰)
        else:
            arm.grip(a.g_open_l, '왼팔 열기')
        q0 = np.asarray(arm.arm_cmd if arm.arm_cmd is not None else arm.wait_js()[:5], float)
        p0, _ = L.fk(q0)
        th0 = math.atan2(p0[1] - L.J1_AXIS[1], p0[0] - L.J1_AXIS[0])
        tgt = w['inner']
        th1 = math.atan2(tgt[1] - L.J1_AXIS[1], tgt[0] - L.J1_AXIS[0])
        p_in = np.array([L.J1_AXIS[0] + la.inner_r * math.cos(th0), L.J1_AXIS[1] + la.inner_r * math.sin(th0), tgt[2]])
        try:                                                  # 반지름 방향 직선으로 안쪽 원까지
            pts = L.line_points(q0, p0, p_in, L.radial(p_in), q0[4], la.mid_speed)
            chk(pts)
            arm.send_points(pts, f'{s_.name}: 안쪽 원으로')
        except RuntimeError:                                  # 안 되면 접은 자세 거쳐 관절 이동
            seed = np.array(s_.seed, float); seed[0] = th0
            q_in, e, ang = L.ik(p_in, L.radial(p_in), seed, s_.roll)
            if e > 1e-3 or ang > 2.0:
                raise RuntimeError(f'왼팔 {s_.name}: 안쪽 원 IK 실패')
            if not B.left_path_ok(q0, q_in, False)[0]:
                arm.move(np.array([q0[0], -1.55, 1.45, 1.45, 0.0]), None, '왼팔 접기')
            arm.move(q_in, None, f'{s_.name}: 안쪽 원으로')
        q = np.asarray(arm.arm_cmd, float)
        if abs(th1 - th0) > math.radians(0.5):
            pts = L.arc_points(q, th0, th1, la.inner_r, tgt[2], s_.roll, la.arc_vel)
            chk(pts)
            arm.send_points(pts, f'{s_.name}: 안쪽 원 따라')
        q = np.asarray(arm.arm_cmd, float)
        arm.send_points(L.line_points(q, w['inner'], w['approach'], s_.d, s_.roll, la.mid_speed), '접근점으로')
        q = np.asarray(arm.arm_cmd, float)
        arm.send_points(L.line_points(q, w['approach'], w['grip'], s_.d, s_.roll, la.slow_speed), '반지름 방향 진입', settle=True)
        g = arm.grip_hold(a.g_close_l, a.squeeze, '소켓 쥐기')
        if g < a.g_miss_l:
            arm.grip(a.g_open_l, '헛잡음 → 열기')
            q = np.asarray(arm.arm_cmd, float)
            arm.send_points(L.line_points(q, w['grip'], w['approach'], s_.d, s_.roll, la.slow_speed), '빠지기')
            raise RuntimeError(f'왼팔 {s_.name} 헛잡음 (닿은 값 {g:.3f} < {a.g_miss_l}). 실제로 쥐었으면 --g-miss-l 을 낮추기')
        segs, _ = L.pull_route(s_, np.asarray(arm.arm_cmd, float), qm_left, la)
        for lab, pts in segs:
            if lab == 'M 으로':                                # 준비 자세에서 멈춤 (M 은 정책이 감)
                break
            chk(pts)
            arm.send_points(pts, lab)
        arm.move(rp['qL'], None, 'ready_L 맞추기')

    import copy as _copy0
    zones_hop = []                                            # 낮은 관절 이동 검사용: 트레이 셋 다 (칸은 모두 차 있다고 봄, 완성품 트레이 여유 더)
    for z in rp['right_P']['zones']:
        z2 = _copy0.copy(z)
        z2.occ = [True] * len(z.occ)
        if z.name == '완성품 트레이':
            z2.top_full = z.top_full + 0.008
        zones_hop.append(z2)

    def hop_points(cur_raw, target_raw, below, z_min):  # noqa: E301  (실패 이유는 hop_points.why)
        """오른팔 낮은 이동: (낮으면 수직으로 hop_lift 올라가기) + 관절 직선(min-jerk). 트레이 영역 검사 실패면 None"""
        cur_raw = np.asarray(cur_raw, float)
        qm = R.to_model(cur_raw)
        p0, x0 = R.fk(qm)
        pts, q_l = [], qm
        if p0[2] < z_min:                                     # 놓은 자리처럼 낮으면 먼저 위로: hop_lift 이상, 트레이 영역 윗면 + 15 mm 이상
            z_top = max(z.top_full for z in zones_hop) + 0.015
            dz_l = max(a.hop_lift, z_top - p0[2])
            try:
                lift = R.line_points(qm, p0, p0 + np.array([0, 0, dz_l]), x0 / np.linalg.norm(x0), float(qm[4]),
                                     ra.mid_speed, d1=R.DOWN)
            except RuntimeError:
                hop_points.why = '출발점에서 위로 올라가기 IK 실패'
                return None
            pts = [(R.to_raw(qq), dt) for qq, dt in lift]
            q_l = lift[-1][0]
        qt = R.to_model(np.asarray(target_raw, float))
        ok_, zn_, pz_ = R.joint_path_ok(np.asarray(q_l, float), qt, below, zones_hop)
        if not ok_:
            hop_points.why = f'{zn_} 영역을 지남 ({pz_[0] * 1000:.0f}, {pz_[1] * 1000:.0f}, {pz_[2] * 1000:.0f} mm)'
            return None
        dq = float(np.max(np.abs(qt - q_l)))
        T = max(0.5, 1.875 * dq / (0.6 * a.ik_fast))
        N = max(5, int(T / 0.05))
        prev = np.asarray(q_l, float)
        for k in range(1, N + 1):
            qq = np.asarray(q_l, float) + (qt - q_l) * L.minjerk(k / N)
            pts.append((R.to_raw(qq), T / N))
            prev = qq
        return pts
    hop_points.why = ''

    def right_pick(i, arm, other_q=None):
        p_ = RP['plugs'][i]
        if RP['plug_up'][i] is None:
            raise RuntimeError(f'{p_.name}: 위 자세 IK 없음')
        chk = (lambda pts: far_from(other_q, pts, 'right')) if other_q is not None else (lambda pts: None)
        up, q_up = RP['plug_up'][i]
        cur = arm.wait_js()[:5] if arm.arm_cmd is None else arm.arm_cmd
        pts = None
        if a.hop:                                            # 낮은 위 자세로 바로 (이동 높이·안쪽 원 안 거침). 영역에 걸리면 3 cm 씩 높여 다시
            whys = []
            for h_ in (a.hop_up, a.hop_up + 0.03, a.hop_up + 0.06):
                if p_.G[2] + h_ > up[2] - 0.005:
                    break                                    # 원래 위 자세보다 높아지면 의미 없음
                try:
                    up_h, q_up_h = R.solve_up(p_, p_.G[2] + h_, ra.min_up)
                except RuntimeError as e:
                    whys.append(f'{h_ * 1000:.0f}mm: {e}')
                    continue
                hop_points.why = ''
                pts = hop_points(cur, R.to_raw(q_up_h), 0.0, p_.G[2] + h_)
                if pts is not None:
                    up, q_up = up_h, q_up_h
                    if h_ > a.hop_up:
                        print(f'      (낮은 이동: 플러그 위 {h_ * 1000:.0f} mm 로)')
                    break
                whys.append(f'{h_ * 1000:.0f}mm: {hop_points.why}')
            if pts is None and whys and isinstance(arm, SagArm):
                print('      (낮은 이동 안 됨 → 예전 경로: ' + ' / '.join(whys) + ')')
        if pts is None:
            pts = B.right_route_to(cur, rp, R.to_raw(q_up), 0.0, zones)
        chk(pts)
        if a.merge_ik:                                       # 그리퍼는 가면서 열기. 내려가기는 따로 (위 자세에서 잰 처짐 보정이 내려갈 때 들어가야 높이가 맞음)
            arm.set_grip_target(a.g_open_r)
            arm.send_points(pts, f'{p_.name} 위로 (가면서 열기)')
        else:
            arm.send_points(pts, f'{p_.name} 위로')
            arm.grip(a.g_open_r, '오른팔 열기')
        zs_ = a.plug_slow_zone
        mid_ = p_.G + np.array([0.0, 0.0, zs_])               # 이 높이까지는 빠르게, 그 아래만 느리게
        fast_ = zs_ > 0 and up[2] - mid_[2] > 0.005
        if fast_:
            q = R.to_model(arm.arm_cmd)
            pts = R.line_points(q, up, mid_, R.DOWN, p_.roll, ra.mid_speed)
            arm.send_points([(R.to_raw(qq), dt) for qq, dt in pts], f'{p_.name} 빠르게 내려가기 (쥐는 점 위 {zs_ * 1000:.0f} mm 까지)')
        q = R.to_model(arm.arm_cmd)
        pts = R.line_points(q, mid_ if fast_ else up, p_.G, R.DOWN, p_.roll, ra.slow_speed, d1=p_.gd)
        arm.send_points([(R.to_raw(qq), dt) for qq, dt in pts], f'{p_.name} 내려가기', settle=True)
        g = arm.grip_hold(a.g_close_r, a.squeeze, '플러그 쥐기')
        q = R.to_model(arm.arm_cmd)
        pts = R.line_points(q, p_.G, mid_ if fast_ else up, p_.gd, p_.roll, ra.slow_speed, d1=R.DOWN)
        if g < a.g_miss_r:
            arm.grip(a.g_open_r, '헛잡음 → 열기')
            arm.send_points([(R.to_raw(qq), dt) for qq, dt in pts], '위로')
            raise RuntimeError(f'오른팔 {p_.name} 헛잡음 (닿은 값 {g:.3f} < {a.g_miss_r}). 실제로 쥐었으면 --g-miss-r 을 낮추기')
        if fast_:                                             # 느리게 빼고 → 빠르게 위로 (한 궤적)
            q1 = pts[-1][0]
            pts = pts + R.line_points(q1, mid_, up, R.DOWN, p_.roll, ra.mid_speed)
        lift_pts = [(R.to_raw(qq), dt) for qq, dt in pts]
        hop_points.why = ''
        back = hop_points(lift_pts[-1][0], rp['qR_raw'], ra.plug_below, -1.0) if a.hop else None
        if back is None and a.hop and isinstance(arm, SagArm):
            print(f'      (ready_R 낮은 이동 안 됨 → 예전 경로: {hop_points.why})')
        if back is not None:                                  # 들어올리기 + ready_R 로 관절 이동을 한 궤적으로
            chk(back)
            arm.send_points(lift_pts + back, f'{p_.name} 들어올려 바로 ready_R 로')
            return
        arm.send_points(lift_pts, f'{p_.name} 들어올리기')
        pts = B.right_route_to(arm.arm_cmd, rp, rp['qR_raw'], ra.plug_below, zones)
        chk(pts)
        arm.send_points(pts, '플러그 들고 ready_R 로')

    def pick_both(si, pi):
        """두 팔 집기. 미리 계산한 두 경로의 모든 점 쌍이 min_dist 이상 떨어져 있으면 동시에, 아니면 차례로.
        먼저 끝난 팔은 준비 자세에서 기다림 (스레드 join)"""
        import threading
        dl = DryArm(left.arm_cmd if left.arm_cmd is not None else left.wait_js()[:5])
        dr = DryArm(right.arm_cmd if right.arm_cmd is not None else right.wait_js()[:5])
        left_pick(si, dl)
        right_pick(pi, dr)
        Lp, Rp = dl.pts[::2], dr.pts[::2]
        dmin = min(arm_distance(ql, qr) for ql in Lp for qr in Rp)
        sag_l.begin(); sag_r.begin()
        if a.pick_sequential or dmin < a.min_dist:
            print(f'  집기: 차례로 (두 경로 최소 거리 {dmin * 1000:.0f} mm)')
            left_pick(si, sag_l, rp['qR_raw'])
            right_pick(pi, sag_r, sag_l.arm_cmd)
            return
        print(f'  집기: 두 팔 동시에 (두 경로 최소 거리 {dmin * 1000:.0f} mm)')
        errs = {}

        def job(name, fn, idx, arm):
            try:
                fn(idx, arm)
            except Exception as e:                           # noqa: BLE001
                errs[name] = e

        th = [threading.Thread(target=job, args=('왼팔', left_pick, si, sag_l)),
              threading.Thread(target=job, args=('오른팔', right_pick, pi, sag_r))]
        for t_ in th:
            t_.start()
        for t_ in th:
            t_.join()
        if errs:
            raise RuntimeError(' / '.join(f'{k}: {v}' for k, v in errs.items()))
        print('  두 팔 준비 자세 도착 → 결합')

    def obs_for(name, arms, target=None):
        feats = info[name]['features']
        obs = {}
        for k, shape in feats.items():
            if k == 'observation.state':
                st = np.concatenate([x.js for x in arms]).astype(np.float32)
                extra = int(shape[0]) - len(st) if shape else 0
                if extra == 5:                                   # 목표 칸 원-핫을 입력으로 받는 정책 (omx_place_tgt)
                    if target not in (1, 2, 3, 4, 5):
                        raise RuntimeError('이 정책은 목표 칸이 필요함 (탑캠 완성품 칸 판정 확인)')
                    oh = np.zeros(5, np.float32); oh[target - 1] = 1.0
                    st = np.concatenate([st, oh])
                obs[k] = st
            elif k.startswith('observation.images.'):
                cam = k.split('.')[-1]
                if cam not in cams or cams[cam].frame is None:
                    raise RuntimeError(f'{cam} 카메라 프레임 없음')
                obs[k] = prep_image(k, cams[cam].frame, shape, a.crop_place if name == 'place' else a.crop_top)
        return obs

    # ---------------------------------------------------------------- 완성품 칸 위치 (녹화 때 놓은 자리)
    place_ref = {}
    if a.place_mode == 'near':
        a.place_takeover = False                             # near: 정책이 끝까지 꽂고 놓음 (place_v4c 테스트와 같게)
    if a.place_takeover and os.path.isdir(a.place_ref):
        import omx_tray_align as TA
        for k_, v in TA.release_points(a.place_ref).items():
            P_ = np.array([p_ for p_, _ in v])
            d_ = R.fk(R.to_model(np.median(np.array([q_ for _, q_ in v]), axis=0)))[1]
            place_ref[k_] = (np.median(P_, axis=0), d_ / np.linalg.norm(d_))    # 놓은 자리, 그때 공구 방향
        print('완성품 칸 위치 (녹화): ' + '  '.join(f'{k_}:({v[0][0] * 1000:.0f},{v[0][1] * 1000:.0f},{v[0][2] * 1000:.0f})'
                                              for k_, v in sorted(place_ref.items())) + ' mm')
    elif a.place_takeover:
        print(f'  (참고) {a.place_ref} 폴더가 없음 → 완성품도 정책만으로 놓음')

    def product_target():
        """탑캠 완성품 트레이에서 순서상 첫 번째 빈 칸 (없거나 판정 못 하면 None)"""
        try:
            occ = detect_slots().get('product')
        except Exception as e:                               # noqa: BLE001
            print(f'  (완성품 칸 판정 못 함: {e})')
            return None
        if occ is None:
            return None
        return next((k_ for k_ in a.order if not occ[k_ - 1]), None)

    def place_takeover(arm, target):
        """정책을 멈추고 IK 로: 지금 높이에서 목표 칸 바로 위로(공구는 녹화 때 놓은 방향) → 수직으로 내려 → 놓기 → 수직으로 빠지기"""
        ref, d_ref = place_ref[target]
        q = np.asarray(arm.wait_js()[:5], float)
        qm = R.to_model(q)
        p0, x0 = R.fk(qm)
        x0 = x0 / np.linalg.norm(x0)
        dxy = float(np.linalg.norm(ref[:2] - p0[:2]))
        print(f'  ⇢ IK 로 넘겨받음: 목표 칸 {target} 까지 수평 {dxy * 1000:.0f} mm, 높이 {(p0[2] - ref[2]) * 1000:+.0f} mm')
        if dxy > a.takeover_r:
            raise RuntimeError(f'목표 칸 {target} 에서 {dxy * 1000:.0f} mm 떨어져 있음 (> {a.takeover_r * 1000:.0f}) → 멈춤')
        arm.arm_cmd = q
        z_rel = ref[2] + a.place_dz
        if a.grip_offset:                                     # 부품이 그리퍼 안에서 치우친 만큼 그리퍼를 반대로
            ref = ref - right_finger_axis(R.to_raw(qm), inward=False) * a.grip_offset / 1000.0
        above = np.array([ref[0], ref[1], max(p0[2], z_rel)])
        pts = R.line_points(qm, p0, above, x0, float(qm[4]), ra.slow_speed, d1=d_ref)
        arm.send_points([(R.to_raw(qq), dt) for qq, dt in pts], f'칸 {target} 바로 위로')
        q1 = R.to_model(arm.arm_cmd)
        down = np.array([ref[0], ref[1], z_rel])
        if above[2] - z_rel > 1e-3:
            pts = R.line_points(q1, above, down, d_ref, float(q1[4]), ra.slow_speed)
            arm.send_points([(R.to_raw(qq), dt) for qq, dt in pts], f'칸 {target} 에 내려놓기')
        arm.grip(a.g_open_r, '놓기')
        q2 = R.to_model(arm.arm_cmd)
        pts = R.line_points(q2, down, down + np.array([0, 0, 0.04]), d_ref, float(q2[4]), ra.slow_speed)
        arm.send_points([(R.to_raw(qq), dt) for qq, dt in pts], '수직으로 빠지기')

    # ---------------------------------------------------------------- 카메라 녹화 (보기용 mp4)
    stage_lab = ['']                                          # 탑캠 녹화에 찍을 지금 단계 (IK / ACT)
    top_n = [0]                                               # 탑캠 세트 녹화: 지금 파일에 들어간 사이클 수

    def set_stage(txt):
        stage_lab[0] = (f'[{top_n[0]}/{a.record_top_set}] ' if a.record_top else '') + txt

    class VideoRec:
        def __init__(self, names=('top', 'left_wrist', 'right_wrist'), size=(320, 240), fps=15, label=False):
            self.th, self.run_ = None, False
            self.names0, self.size, self.fps, self.label = names, size, fps, label

        def start(self, path, fps=None):
            import cv2
            import threading
            if self.th is not None:
                self.stop()
            fps = fps or self.fps
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            names = [n_ for n_ in self.names0 if n_ in cams]
            if not names:
                print(f'  (녹화 안 함: 카메라 {self.names0} 없음)')
                return
            W, H = self.size
            vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), fps, (W * len(names), H))
            self.run_ = True
            label = self.label

            def loop():
                blank = np.zeros((H, W, 3), np.uint8)
                t0_ = time.time()
                while self.run_:
                    t_ = time.time()
                    tiles = []
                    for n_ in names:
                        f_ = cams[n_].frame
                        tiles.append(blank if f_ is None else (f_.copy() if f_.shape[1::-1] == (W, H) else cv2.resize(f_, (W, H))))
                    img = np.hstack(tiles)
                    if label:
                        txt = f'{stage_lab[0]}   {t_ - t0_:5.1f}s'
                        cv2.putText(img, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
                        cv2.putText(img, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
                    vw.write(img)
                    time.sleep(max(0.0, 1.0 / fps - (time.time() - t_)))
                vw.release()

            self.th = threading.Thread(target=loop, daemon=True)
            self.th.start()
            print(f'  (녹화: {path})')

        def stop(self):
            if self.th is not None:
                self.run_ = False
                self.th.join(timeout=2.0)
                self.th = None

    vrec = VideoRec()
    vtop = VideoRec(names=('top',), size=(a.width, a.height), fps=a.fps, label=True)   # --record-top: 탑캠 원본 + 단계 표시

    def record_one(arms, out, meta_extra, label):
        """텔레옵으로 에피소드 하나 녹화 → out 에 저장. 반환: 'ok' / 'fail' / 'drop' / 'quit'"""
        import argparse as _a2
        ta = _a2.Namespace(**vars(a))
        ta.rel = a.rec_teleop == 'rel'
        ta.match_deg_rel = a.solo_match_deg
        ta.ramp = a.solo_ramp if ta.rel else a.tele_ramp
        print(f'\n  [{label}] 리더를 팔로워 근처에 두고 그리퍼를 쥐면 연결 → 녹화 시작'
              + ('  (상대 텔레옵: 연결 순간 차이 유지, 팔로워 안 튐)' if ta.rel else ''))
        if not B.gate_wait(ta, arms, keys_ref[0]):
            return 'quit'
        idx = B.next_index(out)
        ep_dir = os.path.join(out, f'episode_{idx:06d}')
        res, T, S, A, AGE, stale = B.record_episode(ta, arms, list(cams.values()), keys_ref[0], ep_dir)
        for x in arms:
            x.gate = False
            x.release_cmd()
        print('  ■ 텔레옵 끊김')
        if res == 'left' or len(T) < 10:
            import shutil
            shutil.rmtree(ep_dir, ignore_errors=True)
            print('  ✗ 버림')
            return 'drop'
        np.savez_compressed(os.path.join(ep_dir, 'data.npz'), t=T, state=S, action=A, frame_age=AGE)
        names = ([f'left_{j}' for j in JOINTS] if len(arms) == 2 else []) + [f'right_{j}' for j in JOINTS]
        meta = {'episode': idx, 'success': res == 'right', 'frames': int(len(T)), 'fps': a.fps,
                'duration': float(T[-1]), 'skipped_frames': int(stale), 'cameras': list(cams.keys()),
                'state_names': names, 'right_j4_offset_rad': float(R.OFF[3]), 'source': 'cell_record',
                'time': time.strftime('%Y-%m-%d %H:%M:%S'), **meta_extra}
        meta['teleop'] = 'rel' if ta.rel else 'abs'
        meta['teleop_offset_rad'] = [np.round(x.offset[:5], 5).tolist() for x in arms]
        json.dump(meta, open(os.path.join(ep_dir, 'meta.json'), 'w'), ensure_ascii=False, indent=1)
        ok_n, bad_n = B.count_eps(out)
        print(f"  ✓ 저장 {ep_dir} ({'성공' if res == 'right' else '실패로 표시'})  — {out}: 성공 {ok_n}, 실패 {bad_n}")
        return 'ok' if res == 'right' else 'fail'

    keys_ref = [None]

    def record_solo_bi(si, pi):
        """혼자 결합 녹화: 왼팔은 프로그램(IK 경로)이 30 Hz 로 명령, 오른팔은 리더 상대 텔레옵.
        반환 'ok' / 'fail' / 'drop' / 'quit'. 끝나면 왼팔은 (놓았으면) 아래로 빠진 상태"""
        import argparse as _a2
        import threading as _th
        ta = _a2.Namespace(**vars(a))
        ta.ramp, ta.rel, ta.match_deg_rel = a.solo_ramp, True, a.solo_match_deg
        qL0 = np.asarray(left.arm_cmd if left.arm_cmd is not None else left.wait_js()[:5], float)
        qM = np.asarray(qLM, float)
        ok_, bad_ = B.left_path_ok(qL0, qM, True)
        if not ok_:
            print(f'  !! 왼팔 ready_L → M 경로가 받침대 영역을 지남 {np.round(bad_ * 1000)} mm → 이번 건 건너뜀')
            return 'drop'
        g_hold = float(left.grip_cmd if left.grip_cmd is not None else left.wait_js()[5])
        st = {'phase': 'wait', 't0': 0.0, 'open_t': 0.0}
        stop = _th.Event()

        def drive():
            while not stop.is_set():
                now = time.time()
                g = g_hold
                if st['phase'] == 'wait':
                    q = qL0
                elif st['phase'] == 'to_m':
                    u = min(1.0, (now - st['t0']) / max(a.solo_left_t, 0.1))
                    q = qL0 + (qM - qL0) * L.minjerk(u)
                    if u >= 1.0:
                        st['phase'] = 'hold'
                elif st['phase'] == 'hold':
                    q = qM
                else:                                         # open: 그 자리에서 그리퍼만 0.4 s 동안 열기
                    q = qM
                    g = g_hold + (a.g_open_l - g_hold) * L.minjerk(min(1.0, (now - st['open_t']) / 0.4))
                cmd = np.concatenate([q, [g]])
                publish(left, cmd)
                left.sent = cmd
                time.sleep(1.0 / a.fps)

        def on_key(k):
            if k in ('o', 'enter') and st['phase'] in ('to_m', 'hold'):
                st['phase'], st['open_t'] = 'open', time.time()
                print('  ◆ 왼팔 놓기')

        left.scripted = True
        left.sent = np.concatenate([qL0, [g_hold]])
        th = _th.Thread(target=drive, daemon=True)
        th.start()
        try:
            print(f'\n  [결합 혼자 녹화] 오른팔 리더를 팔로워 근처로 두고 그리퍼를 쥐면 연결 → 녹화 시작과 함께 왼팔이 M 으로 ({a.solo_left_t:.1f}s)')
            print('    꽂은 뒤 o 또는 Enter → 왼팔 놓기 → 완성품 살짝 든 다음 → 저장 / ↓ 실패로 저장 / ← 버림')
            if not B.gate_wait(ta, [right], keys_ref[0]):
                return 'quit'
            st['phase'], st['t0'] = 'to_m', time.time()
            idx = B.next_index(a.rec_bi_out)
            ep_dir = os.path.join(a.rec_bi_out, f'episode_{idx:06d}')
            res, T, S, A, AGE, stale = B.record_episode(ta, [left, right], list(cams.values()), keys_ref[0], ep_dir, on_key)
        finally:
            stop.set()
            th.join(timeout=1.0)
            left.scripted = False
            right.gate = False
            right.release_cmd()
        opened = st['phase'] == 'open'
        left.arm_cmd = qM if st['phase'] != 'wait' else qL0
        left.grip_cmd = float(left.sent[5])
        left.sent = None
        print('  ■ 텔레옵 끊김' + (' (왼팔 놓았음)' if opened else ' (왼팔은 아직 쥔 채)'))
        out_res = 'drop'
        if res == 'left' or len(T) < 10:
            import shutil
            shutil.rmtree(ep_dir, ignore_errors=True)
            print('  ✗ 버림')
        else:
            np.savez_compressed(os.path.join(ep_dir, 'data.npz'), t=T, state=S, action=A, frame_age=AGE)
            meta = {'episode': idx, 'success': res == 'right', 'frames': int(len(T)), 'fps': a.fps,
                    'duration': float(T[-1]), 'skipped_frames': int(stale), 'cameras': list(cams.keys()),
                    'state_names': [f'left_{j}' for j in JOINTS] + [f'right_{j}' for j in JOINTS],
                    'right_j4_offset_rad': float(R.OFF[3]), 'source': 'cell_record_solo',
                    'task': 'bimanual insert plug into socket at M', 'socket_slot': si + 1, 'plug_slot': pi + 1,
                    'left': 'ik_scripted', 'left_to_m_s': a.solo_left_t, 'left_released': opened,
                    'ready_L': np.asarray(qL0).tolist(), 'M_hold': qM.tolist(), 'ready_R_raw': rp['qR_raw'].tolist(),
                    'teleop': 'rel', 'teleop_offset_rad': np.round(right.offset[:5], 5).tolist(),
                    'time': time.strftime('%Y-%m-%d %H:%M:%S')}
            json.dump(meta, open(os.path.join(ep_dir, 'meta.json'), 'w'), ensure_ascii=False, indent=1)
            ok_n, bad_n = B.count_eps(a.rec_bi_out)
            print(f"  ✓ 저장 {ep_dir} ({'성공' if res == 'right' else '실패로 표시'})  — 성공 {ok_n}, 실패 {bad_n}")
            out_res = 'ok' if res == 'right' else 'fail'
        if opened:                                            # 왼팔: 놓았으면 그 자리에서 아래로만 빠지기 (위에 오른팔이 완성품 쥐고 있음)
            try:
                p0 = L.fk(qM)[0]
                qs, q_ = [], qM
                for k_ in range(1, 21):
                    q_, err_ = L.ik_pos(p0 - np.array([0, 0, a.solo_m_drop * k_ / 20]), q_, float(qM[4]))
                    if err_ > 1e-3:
                        raise RuntimeError('아래로 IK 실패')
                    qs.append(q_)
                T_ = max(1.0, 1.875 * a.solo_m_drop / 0.03)
                left.send_points([(qq, T_ / len(qs)) for qq in qs], f'왼팔 아래로 {a.solo_m_drop * 1000:.0f} mm 빠지기')
            except RuntimeError as e:
                print(f'  (왼팔 아래로 못 빠짐: {e} → 그대로 둠, 준비 자세로 갈 때 주의)')
        return out_res

    E_from_rec = src.startswith('녹화')

    def insert_takeover():
        """결합 마지막: 오른팔 정책을 멈추고 IK 로. 목표 = 왼팔 손끝(지금) + 녹화 결합 위치 E (+ 그리퍼 치우침 보정)
        → 결합 위치 ins_above 위로 맞춘 뒤 수직으로 꽂기. 왼팔은 그동안 마지막 명령 그대로 (움직이지 않음)"""
        qL_ = np.asarray(left.wait_js()[:5], float)
        qR_ = np.asarray(right.wait_js()[:5], float)
        pL_ = L.fk(qL_)[0]
        tgt = pL_ + E - T_RIGHT                                   # 오른팔 베이스 기준 결합 위치
        qm = R.to_model(qR_)
        p0, x0 = R.fk(qm)
        x0 = x0 / np.linalg.norm(x0)
        if a.grip_offset:
            tgt = tgt - right_finger_axis(qR_, inward=False) * a.grip_offset / 1000.0
        above = tgt + np.array([0, 0, a.ins_above])
        down = tgt - np.array([0, 0, a.ins_extra])
        print(f'  ⇢ 결합 IK 로 넘겨받음: 결합 위치까지 수평 {np.linalg.norm((tgt - p0)[:2]) * 1000:.1f} mm, '
              f'높이 {(p0[2] - tgt[2]) * 1000:+.1f} mm' + (f' (그리퍼 보정 {a.grip_offset:+.1f} mm)' if a.grip_offset else ''))
        right.arm_cmd = qR_
        start = np.array([tgt[0], tgt[1], min(p0[2], above[2])])   # 이미 더 낮으면 그 높이에서 수평만 맞춤
        pts = R.line_points(qm, p0, start, x0, float(qm[4]), ra.slow_speed, d1=R.DOWN)
        right.send_points([(R.to_raw(qq), dt) for qq, dt in pts], '꽂을 자리 바로 위로')
        q1 = R.to_model(right.arm_cmd)
        pts = R.line_points(q1, start, down, R.DOWN, float(q1[4]), a.ins_speed)
        right.send_points([(R.to_raw(qq), dt) for qq, dt in pts], '수직으로 꽂기')
        time.sleep(0.2)

    # ---------------------------------------------------------------- place near: IK 로 목표 칸 위까지 (녹화 --place-near 와 같은 자리)
    import copy as _copy
    rp_place = dict(rp)
    ra_place = _copy.copy(ra)                                  # 완성품 들고 갈 때만 이동 높이·원 반지름을 녹화와 같게
    ra_place.transit_z, ra_place.r_in = a.place_transit_z, a.place_r_in
    rp_place['right_args'] = ra_place
    zones_place = []
    for z in rp['right_P']['zones']:
        z2 = _copy.copy(z)
        z2.occ = [True] * len(z.occ)
        if z.name == '완성품 트레이':
            z2.top_full = z.top_full + a.place_zone_margin
        zones_place.append(z2)
    pz_place = next((z for z in zones_place if z.name == '완성품 트레이'), None)

    def place_go_near(target, filled, next_si=None):
        """완성품 쥔 오른팔을 목표 칸 위로 (완성품 바닥 = 옆 칸 윗면 + near_clear).
        1) 결합 끝 자리가 이동 높이보다 높으면 오른팔만 수직으로 내림 (왼팔은 그동안 안 움직임: 녹화 때 비킨 자리 그대로)
        2) 왼팔 일 (next_si 있으면 다음 소켓 미리 집어 ready_L 에서 대기, 없으면 ready_L 로) 을 스레드로 시작 —
           오른팔 경로와 (min_dist + carry_margin) 이상 떨어지면 오른팔 이동과 동시에, 아니면 오른팔이 칸 위에 도착한 뒤
        3) 오른팔: 돌아서 칸 위로
        반환: 왼팔 스레드 정보 dict (join 은 부르는 쪽) 또는 None"""
        import threading
        if pz_place is not None:
            pz_place.occ = [bool(f) for f in filled]
        pd = rp['right_P']['prods'][target - 1]
        dz0 = ra.product_below + ra.product_top + a.near_clear
        dz_min = ra.product_below + ra.product_top
        dz, q_near = dz0, None
        while dz >= dz_min - 1e-9:
            q_, err, ang = R.ik(pd.G + np.array([0.0, 0.0, dz]), R.DOWN, pd.q, pd.roll)
            if err < 1e-3 and ang < 2.0:
                q_near = R.to_raw(q_)
                break
            dz -= 0.005
        if q_near is None:
            raise RuntimeError(f'product{target} 위 IK 실패')
        cur = np.asarray(right.wait_js()[:5], float)
        qm0 = R.to_model(cur)
        p0, x0 = R.fk(qm0)
        down, t_down = [], 0.0
        if p0[2] > ra_place.transit_z + 0.005:                 # 결합 끝 자리가 이동 높이보다 높으면 원호 IK 가 안 됨 → 먼저 수직으로 내리기 (그동안 왼팔 정지)
            dm = R.line_points(qm0, p0, np.array([p0[0], p0[1], ra_place.transit_z]), x0 / np.linalg.norm(x0),
                               float(qm0[4]), ra.slow_speed * 1.5, d1=R.DOWN)
            down = [(R.to_raw(qq), dt) for qq, dt in dm]
            t_down = sum(dt for _, dt in down)
            cur = np.asarray(down[-1][0], float)
        route = B.right_route_to(cur, rp_place, q_near, ra.product_below, zones_place)
        pts = down + route                                     # 내리기 + 돌아가기를 한 궤적으로 (중간에 안 멈춤)
        k_clear = 0
        t_clear = 0.0                                          # release: 오른팔이 소켓을 왼손가락에서 뽑아 올릴 때까지 왼팔 대기 시간
        if not down and a.bi_cut == 'release':
            z0_, t_ = p0[2], 0.0
            for q_, dt_ in route:
                t_ += dt_
                pq_ = R.fk(R.to_model(q_))[0]
                if pq_[2] - z0_ >= a.bi_lift_wait or np.linalg.norm(pq_ - p0) >= a.bi_lift_wait * 1.5:
                    break
            t_clear = t_ + 0.15
        lab_r = f'IK 로 칸 {target} 위로 (완성품 바닥 +{(dz - dz_min) * 1000:.0f} mm' \
            + (f', 먼저 {p0[2] * 1000:.0f}→{ra_place.transit_z * 1000:.0f} mm 내림' if down else '') + ')'
        if 'bi' not in a.stages:
            right.send_points(pts, lab_r)
            right.arm_cmd = None
            return None
        # 왼팔 일: 계산(경로 미리 보기·거리 검사)도 스레드 안에서 → 오른팔은 기다리지 않고 바로 출발
        right_done = threading.Event()
        job = {'si': next_si, 'err': None, 'th': None}
        rr_ = route[k_clear:]                                   # 왼팔 출발 뒤의 오른팔 자세만 검사
        Rp = [np.asarray(q_, float) for q_, _ in rr_[::max(1, len(rr_) // 30)]] + [np.asarray(route[-1][0], float)]
        if down:
            Rp.append(np.asarray(down[-1][0], float))          # 왼팔은 내리기가 끝난 뒤 출발: 그 뒤 오른팔 자세만 검사

        def job_l():
            try:
                if a.bi_cut == 'release':                    # 결합 자리에서 바로: 오른팔이 위로 뽑아 올린 뒤 → 왼팔은 높이 그대로 공구 축 뒤로 빼고 → ready_L
                    if t_clear > 0:
                        time.sleep(t_clear)                    # 오른팔이 소켓을 들어 올리기 전에는 왼팔 안 움직임 (비틀림 방지)
                    # M 자세는 3축이 한계(1.68 rad) 근처라 몸 쪽으로 빼는 직선은 IK 가 안 됨 → 녹화 시나리오처럼 1축으로 옆(ready_L, 소켓 쪽)으로 비킴
                    left.move(rp['qL'], None, 'ready_L 로 옆으로 비키기 (오른팔이 들어 올린 뒤)', vel=0.6 * a.ik_fast)
                t_start = time.time()
                si_ = job['si']
                cur_l = np.asarray(left.wait_js()[:5], float)
                Lp = None
                if si_ is not None:
                    dl = DryArm(cur_l)
                    try:
                        left_pick(si_, dl)
                        Lp = dl.pts[::2] + [dl.pts[-1]]
                    except RuntimeError as e:
                        print(f'  (왼팔 다음 소켓 미리 집기 안 함: {e})')
                        si_ = job['si'] = None
                if si_ is None and not a.left_via_home and B.left_path_ok(cur_l, rp['qL'], False)[0]:
                    Lp = [cur_l + (rp['qL'] - cur_l) * u for u in np.linspace(0, 1, 11)]
                par = False
                if a.place_parallel and Lp is not None:
                    dmin = min(arm_distance(ql, qr) for ql in Lp for qr in Rp)
                    par = dmin >= a.min_dist + a.carry_margin
                    if not par:
                        print(f'  (왼팔 동시 이동 안 함: 최소 거리 {dmin * 1000:.0f} mm < {(a.min_dist + a.carry_margin) * 1000:.0f} → 오른팔 도착 뒤)')
                if par:
                    time.sleep(max(0.0, t_down - (time.time() - t_start)))   # 오른팔이 내려간 뒤 / 소켓이 빠질 만큼 올라간 뒤 출발
                else:
                    right_done.wait()
                print('  (왼팔: ' + (f'다음 소켓 slot{si_ + 1} 미리 집기' if si_ is not None else 'ready_L 로') + ' 시작)')
                if si_ is not None:
                    sag_l.begin()
                    left_pick(si_, sag_l)
                else:
                    left_to_ready(np.asarray(q_near, float))
            except Exception as e:                               # noqa: BLE001
                job['err'] = e

        job['th'] = threading.Thread(target=job_l, daemon=True)
        job['th'].start()
        try:
            right.send_points(pts, lab_r)
        finally:
            right_done.set()
        right.arm_cmd = None
        return job

    def join_left(job, what='왼팔'):
        """place_go_near 가 시작한 왼팔 스레드 기다림. 반환: 미리 쥔 소켓 칸 번호(0부터) 또는 None"""
        if job is None or job['th'] is None:
            return None
        job['th'].join()
        if job['err'] is not None:
            print(f'  !! {what}: {job["err"]}')
            return None
        return job['si']

    def run_stage(name, arms, keys, target=None):
        """정책 실행. 반환: 'next' / 'abort'"""
        pc.reset(name)
        task = 'bimanual insert plug into socket at M' if name == 'bi' else 'place product'
        start = [np.concatenate([x.js[:5], [x.grip_cmd if x.grip_cmd is not None else x.js[5]]]) for x in arms]
        last = [s.copy() for s in start]
        allow_release = False
        ins_count, waited, release_t, force_release = 0, 0, 0.0, False
        r_held, resume_t0, resume_from = False, None, None
        l_held, l_resume_t0, l_resume_from = False, None, None
        took_over, ik_released = False, False
        done_t, still = None, 0                               # 자동 다음 단계: 끝 조건 만족 시각, 멈춰 있는 프레임 수
        z_rel_r = None                                        # bi: 왼팔이 놓은 순간 오른팔 손끝 높이
        p_rel_l = None                                        # bi: 왼팔이 놓은 순간 왼팔 손끝 위치
        log = None
        p_ins = None
        os.makedirs('infer_logs', exist_ok=True)
        log_path = time.strftime(f'infer_logs/{name}_%Y%m%d_%H%M%S.csv')
        log = open(log_path, 'w')
        if name == 'bi':
            log.write('t,Dx_mm,Dy_mm,Dz_mm,insert_p,inserted,released,right_held,policy_left_grip,cmd_left_grip\n')
        else:
            log.write('t,policy_grip,cmd_grip,meas_grip,g_floor\n')
        print(f'  (기록: {log_path})')
        paused = False
        t0 = time.time()
        n, ms_sum, t_rate = 0, 0.0, time.time()
        print(f'  ▶ [{name}] 정책 실행  (→ 다음 / ← 중단 / space 일시정지' + (' / o 왼팔 놓기 허용' if name == 'bi' else '') + ')')
        while True:
            k = keys.get(0.0)
            if k in ('right', 'left'):
                if log is not None:
                    log.close()
                return 'next' if k == 'right' else 'abort'
            if k == 'space':
                paused = not paused
                print('  ⏸ 일시정지' if paused else '  ▶ 계속')
            if k == 'o':
                force_release = True
                print('  (왼팔 놓기 강제)')
            if paused:
                time.sleep(0.03)
                continue
            if time.time() - t0 > a.max_time:
                print(f'  ⏱ {a.max_time:.0f} s 지남 → 멈춤 (→ 다음 / ← 중단)')
                paused = True
                continue
            tick = time.time()
            act, ms, p_ins = pc.act(name, obs_for(name, arms, target), task, insert=(name == 'bi' and a.release == 'vision'))
            ms_sum += ms
            u = min(1.0, (time.time() - t0) / a.ramp) if a.ramp > 0 else 1.0
            cmds = []
            for i, arm in enumerate(arms):
                tgt = act[6 * i: 6 * i + 6]
                c = start[i] + (tgt - start[i]) * L.minjerk(u)            # 시작 때 천천히 섞기
                c[:5] = last[i][:5] + np.clip(c[:5] - last[i][:5], -a.max_step, a.max_step)
                if arm.g_floor is not None:
                    c[5] = max(c[5], arm.g_floor)                          # 그리퍼 과부하 방지 하한
                if arm.g_min is not None:
                    c[5] = max(c[5], arm.g_min)
                cmds.append(c)
            if name == 'place' and (any(a.place_shift) or a.place_finger_shift):
                dp = np.array(a.place_shift) / 1000.0 + right_finger_axis(cmds[0]) * a.place_finger_shift / 1000.0
                cmds[0] = shift_right_tip(cmds[0], dp * L.minjerk(u))
            if name == 'bi' and any(a.right_shift):
                cmds[1] = shift_right_tip(cmds[1], np.array(a.right_shift) / 1000.0 * L.minjerk(u))
            if name == 'bi':
                # ---- 왼팔 놓기는 규칙이 결정: 꽂힘이 insert_hold 프레임 연속 → 왼팔 열기 / 그 전엔 무조건 쥠
                pL = L.fk(left.js[:5])[0]
                pR = R.fk(R.to_model(right.js[:5]))[0] + T_RIGHT
                D = (pR - pL) - E
                dxy = float(np.linalg.norm(D[:2]))
                if a.insert_takeover and E_from_rec and not took_over and not allow_release \
                        and dxy < a.ins_takeover_r and D[2] < a.ins_takeover_z:
                    took_over = True
                    try:
                        insert_takeover()
                    except RuntimeError as e:
                        print(f'  !! 결합 IK 실패: {e} → 정책으로 계속')
                    # 꽂은 뒤: 정책이 다시 이어받을 때 지금 자세에서 천천히 (팔이 튀지 않게)
                    last = [np.concatenate([arms[0].js[:5], [cmds[0][5]]]), np.concatenate([right.arm_cmd, [cmds[1][5]]])]
                    r_held, resume_t0, resume_from = False, None, None
                    if a.release != 'vision':
                        force_release = True                          # 비전이 아니면 IK 로 꽂은 걸 결합으로 봄
                    continue
                if a.release == 'vision':
                    inserted = p_ins is not None and p_ins >= thr_ins
                    near = p_ins is not None and p_ins >= a.block_p          # 분류기가 '거의 꽂힘' 이라고 볼 때부터 오른팔 상승 막기
                elif a.release == 'fk':
                    inserted = abs(D[2]) < a.insert_z_tol and dxy < a.insert_xy_tol
                    near = dxy < a.engage_xy and D[2] < a.engage_z
                else:                                                         # manual / policy
                    inserted = False
                    near = dxy < a.engage_xy and D[2] < a.engage_z
                ins_count = ins_count + 1 if inserted else 0
                if not allow_release and (ins_count >= a.insert_hold or force_release):
                    allow_release, release_t = True, time.time()
                    left.g_floor = None
                    print('  ✓ 결합 확인' + (f' (꽂힘 확률 {p_ins:.2f})' if p_ins is not None else '') + (' [o 키]' if force_release else '') + ' → 왼팔 열기')
                wants_open_l = act[5] > (left.g_floor or 0) + 0.04      # 정책은 왼팔을 놓으려 함
                gate_ok = True
                if a.release == 'policy' and a.policy_gate and E_from_rec:   # 정책이 열려 해도 두 손끝 위치가 꽂힌 자리(녹화 평균)와 맞을 때만
                    gate_ok = abs(D[2]) < a.insert_z_tol and dxy < a.insert_xy_tol
                if a.release == 'policy' and not allow_release and wants_open_l and not gate_ok:
                    if n % 15 == 0:
                        print(f'  (정책이 왼팔을 열려 함 → 아직 안 꽂힘: 높이 {D[2] * 1000:+.1f} mm / 수평 {dxy * 1000:.1f} mm, '
                              f'기준 ±{a.insert_z_tol * 1000:.0f} / {a.insert_xy_tol * 1000:.0f} mm → 쥔 채 대기)')
                if a.release == 'policy' and not allow_release and wants_open_l and gate_ok:
                    allow_release, release_t = True, time.time()        # policy: 정책이 왼팔을 열면 그걸 결합으로 봄 (bi_v4 는 녹화 때 사람이 놓은 것까지 학습)
                    left.g_floor = None
                    print(f'  ✓ 정책이 왼팔을 엶 (명령 {act[5]:.3f}, 높이 {D[2] * 1000:+.1f} mm 수평 {dxy * 1000:.1f} mm) → 결합으로 보고 진행')
                if not allow_release:
                    if a.release != 'policy' or cmds[0][5] > (left.g_floor or 0) + 0.04:
                        cmds[0][5] = left.g_floor if left.g_floor is not None else left.js[5]
                else:
                    cmds[0][5] = max(cmds[0][5], a.g_open_l) if a.release != 'policy' else cmds[0][5]
                # ---- 왼팔: 결합 확인 전에는 정책이 놓고 내려가려 해도 그 자리에서 대기 (쥔 채로 끌어내리기 방지)
                l_block = not allow_release and a.release != 'policy' and not a.no_left_hold and (near or wants_open_l)
                if l_block:
                    cmds[0][:5] = last[0][:5]
                    if not l_held:
                        why = '정책이 놓으려 함' if wants_open_l else '두 팔이 붙는 중'
                        print(f'  (왼팔 대기: 아직 결합 확인 안 됨 [{why}]'
                              + (f', 꽂힘 확률 {p_ins:.2f} / 기준 {thr_ins:.2f}' if p_ins is not None else '')
                              + ')  ※ o 는 눈으로 꽂힌 게 확실할 때만')
                    l_held = True
                elif l_held:
                    l_held = False
                    l_resume_t0, l_resume_from = time.time(), last[0].copy()
                if l_resume_t0 is not None:
                    v_ = (time.time() - l_resume_t0) / a.resume_ramp
                    if v_ >= 1.0:
                        l_resume_t0 = None
                    else:
                        g_ = cmds[0][5]
                        cmds[0] = l_resume_from + (cmds[0] - l_resume_from) * L.minjerk(v_)
                        cmds[0][5] = g_
                        cmds[0][:5] = last[0][:5] + np.clip(cmds[0][:5] - last[0][:5], -a.max_step / 3, a.max_step / 3)
                # ---- IK 로 꽂은 뒤: 왼팔이 놓고 0.6 s 지날 때까지 오른팔은 꽂은 자리에 그대로 (정책이 흔들지 못하게)
                if took_over and not ik_released:
                    if allow_release and time.time() - release_t >= 0.6:
                        ik_released = True
                        resume_t0, resume_from = time.time(), last[1].copy()
                        print('  (오른팔 정책으로 돌아감: 천천히 따라감)')
                    else:
                        cmds[1] = last[1].copy()
                # ---- 오른팔: 소켓 근처에서는 왼팔이 놓고 0.6 s 지날 때까지 위로 못 감 (놓기 전에 빼버리는 것 방지)
                block_up = (not allow_release and near) or (allow_release and time.time() - release_t < 0.6)
                if block_up and not a.no_right_hold:
                    z_cmd = R.fk(R.to_model(cmds[1][:5]))[0][2]
                    if z_cmd > pR[2] + 0.001:
                        cmds[1] = last[1].copy()
                        if not r_held:
                            print('  (오른팔 위로 못 감: 왼팔이 아직 쥐고 있음' + (f', 꽂힘 확률 {p_ins:.2f}' if p_ins is not None else '') + ')')
                        r_held = True
                if not allow_release and near:
                    waited += 1
                    if waited % (2 * a.fps) == 0:
                        print(f'  (꽂힘 대기 {waited / a.fps:.0f} s' + (f': 꽂힘 확률 {p_ins:.2f} / 기준 {thr_ins:.2f}' if p_ins is not None else '')
                              + ') — 꽂혔으면 o')
                if log is not None:
                    log.write(f'{time.time() - t0:.3f},{D[0] * 1000:.1f},{D[1] * 1000:.1f},{D[2] * 1000:.1f},'
                              f'{-1 if p_ins is None else p_ins:.3f},{int(inserted)},'
                              f'{int(allow_release)},{int(r_held)},{act[5]:.3f},{cmds[0][5]:.3f}\n')
                # 멈췄던 오른팔이 다시 움직일 때: 정책 목표가 멀리 가 있으니 한 번에 따라가지 말고 천천히
                if r_held and not block_up:
                    r_held = False
                    resume_t0, resume_from = time.time(), last[1].copy()
                    print('  (오른팔 다시 움직임: 천천히 따라감)')
                if resume_t0 is not None:
                    v = (time.time() - resume_t0) / a.resume_ramp
                    if v >= 1.0:
                        resume_t0 = None
                    else:
                        cmds[1] = resume_from + (cmds[1] - resume_from) * L.minjerk(v)
                        cmds[1][:5] = last[1][:5] + np.clip(cmds[1][:5] - last[1][:5], -a.max_step / 3, a.max_step / 3)
                # 두 팔 거리
                dmin = arm_distance(cmds[0][:5], cmds[1][:5])
                if dmin < a.min_dist:
                    print(f'  !! 두 팔 링크 거리 {dmin * 1000:.0f} mm < {a.min_dist * 1000:.0f} → 정지 (→ 다음 / ← 중단 / space 계속)')
                    paused = True
                    continue
            if name == 'place':
                log.write(f'{time.time() - t0:.3f},{act[5]:.3f},{cmds[0][5]:.3f},{arms[0].js[5]:.3f},'
                          f'{-1 if arms[0].g_floor is None else arms[0].g_floor:.3f}\n')
                if n % 15 == 0 and act[5] > (arms[0].g_floor or 0) + 0.05:
                    print(f'  (정책이 오른팔 그리퍼를 여는 중: 명령 {act[5]:.3f}, 쥔 값 {arms[0].g_floor or 0:.3f})')
            if name == 'place' and a.place_takeover and target in place_ref:
                p_now = R.fk(R.to_model(arms[0].js[:5]))[0]
                ref_ = place_ref[target][0]
                d_xy = float(np.linalg.norm(p_now[:2] - ref_[:2]))
                low = p_now[2] < ref_[2] + a.takeover_dz
                opening = act[5] > (arms[0].g_floor or 0) + 0.05
                if opening:                                         # 넘겨받기 전에는 정책이 그리퍼를 못 열게 (쥔 채로)
                    cmds[0][5] = arms[0].g_floor if arms[0].g_floor is not None else cmds[0][5]
                # 넘겨받기: 목표 칸 가까이(수평 takeover_r 안)에서 내려오거나 정책이 놓으려 할 때
                if (low or opening) and d_xy <= a.takeover_r:
                    log.close()
                    try:
                        place_takeover(arms[0], target)
                    except RuntimeError as e:
                        print(f'  !! {e}')
                        return 'abort'
                    return 'next'
            if a.auto_next:
                # 끝 조건: bi = 왼팔 놓은 뒤 / place = 정책이 그리퍼를 연 뒤. 그 뒤 팔이 멈추면(또는 최대 시간) 다음 단계
                if done_t is None:
                    if name == 'bi' and allow_release:
                        done_t = release_t
                    elif name == 'place' and not (a.place_takeover and target in place_ref) \
                            and act[5] > (arms[0].g_floor or 0) + 0.1:
                        done_t = time.time()
                        print('  ✓ 완성품 놓음')
                if done_t is not None:
                    mv = max(float(np.max(np.abs(c[:5] - l_[:5]))) for c, l_ in zip(cmds, last))
                    still = still + 1 if mv < a.still_rad else 0
                    el = time.time() - done_t
                    lifted = False
                    if name == 'bi' and a.bi_cut == 'release':      # 왼팔 그리퍼가 실제로 열리면 바로 끝 → IK 가 이어받음
                        lifted = el > 0.15 and (left.js[5] > 0.15 or el > 0.6)
                    elif name == 'bi' and a.bi_done_lift > 0:          # 녹화 시나리오대로: 왼팔 놓기 → 오른팔 들기 → 왼팔 비키기까지 정책이 한 뒤 끝
                        z_r = R.fk(R.to_model(right.js[:5]))[0][2]
                        p_l = L.fk(left.js[:5])[0]
                        if z_rel_r is None:
                            z_rel_r, p_rel_l = z_r, p_l
                        lifted = el > 0.6 and z_r - z_rel_r > a.bi_done_lift \
                            and float(np.linalg.norm(p_l - p_rel_l)) > a.bi_done_left
                    if name == 'place' and a.place_done_open > 0:    # 정책이 그리퍼를 실제로 열었으면 바로 끝 (위로 빼는 건 다음 IK 경로가 함)
                        lifted = el > 0.3 and arms[0].js[5] > (arms[0].g_floor or 0) + a.place_done_open
                    if lifted or (el > a.after_min and still >= int(0.5 * a.fps)) or el > a.after_max:
                        for arm, c in zip(arms, cmds):
                            publish(arm, c)
                            arm.arm_cmd, arm.grip_cmd = c[:5].copy(), float(c[5])
                        log.close()
                        why_ = ('' if not lifted else (', 왼팔 열림 → IK 로' if a.bi_cut == 'release' else ', 오른팔 들고 왼팔 비킴')
                                if name == 'bi' else ', 그리퍼 열림 확인')
                        print(f'  → {name} 끝 (자동, {el:.1f} s 뒤{why_})')
                        return 'next'
            alpha = a.smooth_place if name == 'place' else a.smooth_bi
            if 0.0 < alpha < 1.0:                                   # 떨림 줄이기: 관절 명령 지수 평활 (그리퍼 제외)
                for i in range(len(cmds)):
                    cmds[i][:5] = last[i][:5] + alpha * (cmds[i][:5] - last[i][:5])
            for arm, c in zip(arms, cmds):
                publish(arm, c)
                arm.arm_cmd, arm.grip_cmd = c[:5].copy(), float(c[5])
            last = cmds
            n += 1
            if n % 90 == 0:
                hz = 90 / (time.time() - t_rate)
                t_rate = time.time()
                print(f'  ... {hz:.0f} Hz, 추론 {ms_sum / 90:.0f} ms')
                ms_sum = 0.0
            time.sleep(max(0.0, 1.0 / a.fps - (time.time() - tick)))

    if place_only:
        run_place_eval(a, right, rp, zones, run_stage, info, vrec)
        for c in cams.values():
            c.stop()
        right.close()
        return

    with B.Keys() as keys:
        keys_ref[0] = keys
        try:
            go_ready(True)
            tgt_place = None
            pipe = a.pipeline and a.auto_pick and not a.record and 'bi' in a.stages and 'place' in a.stages \
                and a.place_mode == 'near'
            left_job, pre_si, occ_track, right_away = None, None, None, False   # 겹치기: 왼팔 스레드 / 미리 쥔 소켓 / 이어 쓰는 칸 상태 / 오른팔이 준비 자세 밖

            def reset_pipe():
                nonlocal left_job, pre_si, occ_track, right_away
                if left_job is not None:
                    join_left(left_job)
                left_job, pre_si, occ_track, right_away = None, None, None, False

            def right_to_ready():
                cur_r = right.wait_js()[:5]
                ok_, _, _ = B.right_path_ok(cur_r, rp['qR_raw'], 0.0, zones)
                if ok_:
                    right.move(rp['qR_raw'], a.g_open_r, 'ready_R 로', vel=0.6 * a.ik_fast)
                else:
                    right.send_points(B.right_route_to(cur_r, rp, rp['qR_raw'], 0.0, zones), '위로 들고 돌아 ready_R 로')

            while True:
                print('\n===== 새 사이클 =====')
                if 'bi' in a.stages and a.auto_pick:
                    if keys.get(0.0) == 'q':
                        break
                    if left_job is not None:                      # 왼팔이 다음 소켓 미리 집는 중: 끝날 때까지 안 기다리고 오른팔은 바로 플러그로 (결합 전에 join)
                        pre_si = left_job['si']
                        if pre_si is None:                        # 미리 집기 안 하는 경우(ready_L 로만): 기다렸다가 평소처럼
                            join_left(left_job)
                            left_job = None
                    quit_, last_msg = False, None
                    while True:                                   # 부품이 없거나 트레이가 꽉 차면 끝내지 말고 대기
                        if occ_track is not None and last_msg is None:
                            occ = occ_track                       # 겹치기: 지난 사이클 판정 + 쓴 칸 반영 (오른팔이 트레이 위라 탑캠이 가려질 수 있음)
                        else:
                            if right_away:                        # 탑캠 시야 확보 + 판정 대기는 준비 자세에서
                                right_to_ready()
                                right_away = False
                            occ = detect_slots() if last_msg is None else detect_slots_quiet()
                        si = pre_si if pre_si is not None else \
                            next((k - 1 for k in a.pick_order if occ.get('socket', [False] * 5)[k - 1]), None)
                        pi = next((k - 1 for k in a.pick_order if occ.get('plug', [False] * 5)[k - 1]), None)
                        full = 'product' in occ and all(occ['product'])
                        if si is not None and pi is not None and not full:
                            if last_msg is not None:
                                print('  부품 들어옴 → 시작')
                                detect_slots()
                            break
                        if occ is occ_track:                      # 이어 쓴 상태로는 부족 → 실제로 다시 봄
                            occ_track = None
                            continue
                        msg = ('소켓 없음 ' if si is None else '') + ('플러그 없음 ' if pi is None else '') \
                            + ('완성품 트레이 꽉 참' if full else '')
                        if msg != last_msg:
                            print(f'  대기: {msg} (채우면 자동으로 시작, q 종료)')
                            last_msg = msg
                        k_ = keys.get(1.0)
                        if k_ == 'q':
                            quit_ = True
                            break
                    if quit_:
                        break
                    tgt_place = next((k_ for k_ in a.order if not occ.get('product', [False] * 5)[k_ - 1]), None)
                    print(f'  소켓 slot{si + 1} / 플러그 plug{pi + 1} / 완성품 → 칸 {tgt_place}')
                    if a.record_video:
                        vrec.start(os.path.join(a.record_video, time.strftime('cycle_%Y%m%d_%H%M%S.mp4')))
                    if a.record_top:
                        if vtop.th is None:                      # 세트 첫 사이클에서 새 파일 시작
                            top_n[0] = 0
                            vtop.start(os.path.join(a.record_top, time.strftime('top_set_%Y%m%d_%H%M%S.mp4')))
                        top_n[0] += 1
                        print(f'  (탑캠 세트 녹화: {top_n[0]}/{a.record_top_set})')
                    if pre_si is not None:                        # 왼팔은 소켓 쥐는 중/쥐고 ready_L → 오른팔만 집기 (놓은 자리에서 바로)
                        set_stage('IK pick (plug, socket already held)')
                        print(f'  왼팔: slot{si + 1} 소켓 미리 집기 → 오른팔은 바로 plug{pi + 1} 집기')
                        sag_r.begin()
                        right_pick(pi, sag_r, rp['qL'])
                        got = join_left(left_job, '왼팔 미리 집기')
                        left_job = None
                        if got is None:                           # 미리 집기 실패 → 지금 다시 판정해서 차례로 집기
                            left_to_ready(rp['qR_raw'])
                            occ_ = detect_slots()
                            si = next((k - 1 for k in a.pick_order if occ_.get('socket', [False] * 5)[k - 1]), None)
                            if si is None:
                                raise RuntimeError('왼팔 미리 집기 실패 후 소켓 없음')
                            sag_l.begin()
                            left_pick(si, sag_l, rp['qR_raw'])
                        pre_si = None
                    else:
                        set_stage('IK pick (socket / plug)')
                        if right_away:
                            right_to_ready()
                        pick_both(si, pi)
                    right_away = False
                    if a.record and a.rec_solo:
                        r1 = record_solo_bi(si, pi)
                        if r1 == 'quit':
                            break
                        if not keys.wait_enter('  오른팔(과 왼팔)에 남은 완성품·부품을 손으로 받을 준비 → Enter → 그리퍼 열고 준비 자세로 (q 종료)'):
                            break
                        right.grip(a.g_open_r, '오른팔 열기'); left.grip(a.g_open_l, '왼팔 열기')
                        go_ready(False)
                        continue
                    if a.record:
                        filled = [k_ for k_ in a.order if occ.get('product', [False] * 5)[k_ - 1]]
                        r1 = record_one([left, right], a.rec_bi_out,
                                        {'task': 'bimanual insert plug into socket at M', 'socket_slot': si + 1,
                                         'plug_slot': pi + 1, 'ready_L': rp['qL'].tolist(), 'ready_R_raw': rp['qR_raw'].tolist()},
                                        '결합: 꽂고 → 왼팔 놓고 아래로, 오른팔 중간 자리 → 저장 →')
                        if r1 == 'quit':
                            break
                        r2 = 'skip'
                        if r1 != 'drop' and tgt_place is not None and not a.rec_no_place:
                            r2 = record_one([right], a.rec_place_out,
                                            {'task': f'place product into slot {tgt_place}', 'target_slot': tgt_place,
                                             'filled_slots': filled, 'layout': 'cell', 'order': list(a.order)},
                                            f'완성품: 칸 {tgt_place} 에 놓고 → 저장 →')
                            if r2 == 'quit':
                                break
                        if not keys.wait_enter('  준비 자세로 돌아감: 그리퍼에 남은 부품이 있으면 손으로 받을 준비 후 Enter (q 종료)'):
                            break
                        right.grip(a.g_open_r, '오른팔 열기'); left.grip(a.g_open_l, '왼팔 열기')
                        go_ready(False)
                        continue
                elif 'bi' in a.stages:
                    if not keys.wait_enter('  왼팔 그리퍼에 소켓을 넣고 Enter (q 종료)'):
                        break
                    left.grip_hold(a.g_close_l, a.squeeze, '소켓 쥐기')
                    if not keys.wait_enter('  오른팔 그리퍼에 플러그를 넣고 Enter (q 종료)'):
                        break
                    right.grip_hold(a.g_close_r, a.squeeze, '플러그 쥐기')
                if 'bi' in a.stages:
                    for s_ in range(0 if a.auto_pick else int(a.countdown), 0, -1):
                        print(f'  {s_}...', flush=True); time.sleep(1.0)
                    set_stage('ACT bimanual insert (bi_v4)')
                    res = run_stage('bi', [left, right], keys)
                    left.arm_cmd = right.arm_cmd = None        # 팔은 측정 위치에서 다시, 그리퍼는 마지막 명령 유지
                    if res == 'abort':
                        print('  ✗ 중단 → 준비 자세로')
                        reset_pipe()
                        if a.auto_pick and not keys.wait_enter('  그리퍼에 남은 부품을 손으로 받을 준비하고 Enter (q 종료)'):
                            break
                        go_ready(False)
                        continue
                else:
                    if not keys.wait_enter('  오른팔 그리퍼에 완성품을 넣고 Enter (q 종료)'):
                        break
                    right.grip_hold(a.g_close_r, a.squeeze, '완성품 쥐기')
                if 'place' in a.stages:
                    res = None
                    if a.place_mode == 'near':
                        occ_p = None
                        if a.auto_pick and 'product' in occ:          # 사이클 시작 때 판정 그대로 (결합 동안 트레이는 안 바뀜, 다시 안 봄)
                            occ_p = list(occ['product'])
                        else:
                            try:
                                occ_p = detect_slots_quiet().get('product', [False] * 5)
                            except Exception as e:                    # noqa: BLE001
                                print(f'  (완성품 칸 판정 못 함: {e})')
                        if not a.auto_pick or tgt_place is None:
                            tgt_place = next((k_ for k_ in a.order if occ_p is not None and not occ_p[k_ - 1]), None)
                        if tgt_place is None:
                            print('  !! 완성품 놓을 빈 칸을 못 찾음 (탑캠 확인)')
                            res = 'abort'
                        else:
                            filled_ = [bool(occ_p[i]) if occ_p is not None else True for i in range(5)]
                            filled_[tgt_place - 1] = False
                            print(f'  완성품 → 칸 {tgt_place}  (차 있음: {[i + 1 for i, f in enumerate(filled_) if f] or "없음"})')
                            next_si = None
                            if pipe:                              # 다음 소켓: 이번 판정에서 쓴 칸 빼고
                                soc_ = list(occ.get('socket', [False] * 5))
                                soc_[si] = False
                                next_si = next((k - 1 for k in a.pick_order if soc_[k - 1]), None)
                            try:
                                set_stage(f'IK move to slot {tgt_place}')
                                left_job = place_go_near(tgt_place, filled_, next_si)
                            except RuntimeError as e:
                                print(f'  !! 칸 {tgt_place} 위로 못 감: {e}')
                                res = 'abort'
                    elif not a.auto_pick:
                        tgt_place = product_target() if a.place_takeover and place_ref else None
                    if res is None:
                        set_stage(f'ACT place product (place_v4c) -> slot {tgt_place}')
                        res = run_stage('place', [right], keys, tgt_place)
                    right.arm_cmd = None
                    if res == 'abort':
                        print('  ✗ 중단 (완성품은 쥔 채로 멈춤)')
                        reset_pipe()
                        if not keys.wait_enter('  완성품을 손으로 받을 준비하고 Enter → 그리퍼 열고 준비 자세로 (q 종료)'):
                            break
                if not a.auto_pick and not keys.wait_enter('  준비 자세로 돌아갈까요? Enter (완성품이 그리퍼에 남아 있으면 먼저 빼기) / q 종료'):
                    break
                if pipe and res == 'next':                        # 겹치기: 준비 자세 안 거치고 다음 사이클 (오른팔은 놓은 자리에서 바로 플러그로)
                    occ_track = {k_: list(v_) for k_, v_ in occ.items()}
                    occ_track.setdefault('socket', [False] * 5)[si] = False
                    occ_track.setdefault('plug', [False] * 5)[pi] = False
                    occ_track.setdefault('product', [False] * 5)[tgt_place - 1] = True
                    if right.js[5] < a.g_open_r - 0.2:
                        right.grip(a.g_open_r, '오른팔 열기')
                    right_away = True
                else:
                    reset_pipe()
                    right.grip(a.g_open_r, '오른팔 열기')
                    set_stage('IK return')
                    go_ready(False)
                vrec.stop()
                if top_n[0] >= a.record_top_set:                 # 세트 다 찍으면 파일 닫기 (중간에 끝내도 finally 에서 닫힘)
                    vtop.stop()
                    print(f'  (탑캠 세트 녹화 끝: {a.record_top_set} 사이클)')
        except KeyboardInterrupt:
            print('\n중단')
        except RuntimeError as e:
            print(f'\n정지: {e}')
        finally:
            vrec.stop()
            vtop.stop()
            for c in cams.values():
                c.stop()
            left.close(); right.close()


def run_place_eval(a, right, rp, zones, run_stage, info, vrec=None):
    """완성품 꽂기만 시험: 시작 자세(녹화 때와 같은 결합 끝 자세 평균) → 완성품 쥐기 → place 정책 → 결과 기록"""
    import random
    q_start = np.array(a.place_start, float)
    order = list(a.order)
    out = 'infer_logs/place_eval.csv'
    os.makedirs('infer_logs', exist_ok=True)
    new = not os.path.exists(out)
    f = open(out, 'a')
    if new:
        f.write('time,target,filled,layout,result\n')
    res_names = {'1': '성공', '2': '다른 칸에 꽂음', '3': '못 꽂음(빗나감·걸림)', '4': '떨어뜨림', '5': '기타'}
    stats = {}

    def go_start():
        cur = right.wait_js()[:5]
        ok, zn, bad = B.right_path_ok(cur, q_start, 0.0, zones)
        if ok:
            right.move(q_start, a.g_open_r, '시작 자세로')
        else:
            right.send_points(B.right_route_to(cur, rp, q_start, 0.0, zones), '위로 들고 돌아 시작 자세로')
            right.grip(a.g_open_r, '열기')

    n = 0
    with B.Keys() as keys:
        try:
            go_start()
            while True:
                # 트레이 배치: 녹화 때처럼 순서대로 + 가끔 중간 빈 칸
                k = n % len(order)
                if random.random() < a.gap_frac:
                    while True:
                        filled = sorted(s_ for s_ in order if random.random() < 0.5)
                        empty = [s_ for s_ in order if s_ not in filled]
                        if empty and filled and any(order.index(x) > order.index(empty[0]) for x in filled):
                            break
                    target, layout = empty[0], 'gap'
                else:
                    target, filled, layout = order[k], sorted(order[:k]), 'sequence'
                print(f'\n===== 시험 {n + 1}: 칸 {filled if filled else "없음"} 채움 → 정답 칸 {target}'
                      + ('  [중간 빈 칸]' if layout == 'gap' else '') + ' =====')
                if not keys.wait_enter('  트레이 맞추고, 완성품을 오른팔 그리퍼에 넣고 Enter (q 종료)'):
                    break
                right.grip_hold(a.g_close_r, a.squeeze, '완성품 쥐기')
                for s_ in range(int(a.countdown), 0, -1):
                    print(f'  {s_}...', flush=True); time.sleep(1.0)
                if a.record_video and vrec is not None:
                    vrec.start(os.path.join(a.record_video, time.strftime(f'place_slot{target}_%Y%m%d_%H%M%S.mp4')))
                run_stage('place', [right], keys, target)
                if vrec is not None:
                    vrec.stop()
                right.arm_cmd = None
                keys.flush()
                print('  결과?  1 성공 / 2 다른 칸에 꽂음 / 3 못 꽂음 / 4 떨어뜨림 / 5 기타 / 0 기록 안 함')
                r = None
                while r is None:
                    kk = keys.get(0.1)
                    if kk in ('0', '1', '2', '3', '4', '5'):
                        r = kk
                if r != '0':
                    f.write(f"{time.strftime('%H:%M:%S')},{target},{' '.join(map(str, filled))},{layout},{res_names[r]}\n")
                    f.flush()
                    st = stats.setdefault(target, [0, 0])
                    st[0] += r == '1'
                    st[1] += 1
                    print('  기록: ' + res_names[r] + '   |  칸별 성공 ' + '  '.join(f'{t_}:{v[0]}/{v[1]}' for t_, v in sorted(stats.items())))
                    n += 1
                if not keys.wait_enter('  완성품을 빼고(또는 그대로 두고) Enter → 시작 자세로 (q 종료)'):
                    break
                right.grip(a.g_open_r, '열기')
                go_start()
        except KeyboardInterrupt:
            print('\n중단')
        except RuntimeError as e:
            print(f'\n정지: {e}')
        finally:
            f.close()
            tot = sum(v[1] for v in stats.values())
            ok_ = sum(v[0] for v in stats.values())
            print(f'\n이번 시험: {ok_}/{tot} 성공  (기록 {out})')


if __name__ == '__main__':
    main()
