"""모방학습(잡기 구간) 공용 계산: 녹화·실행이 같은 규칙을 쓰게 (D29·D30). ROS·LeRobot 없음 (테스트 가능).

단위는 ROS 그대로 (rad, 관절 이름 joint1~5·gripper_joint_1). 저장 경로(mobile_robot_arm/config/tray_seq.json, LeRobot 단위)는 to_rad 로 바꿔 씀.
"""
import math

from mobile_robot_arm.joint_units import JOINTS, lerobot_to_rad

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
ARM = NAMES[:5]
DOWN = ('joint2', 'joint3', 'joint4')            # 들기·팔꿈치·손목 = 내려가기/올라오기
U = math.pi / 100                                # LeRobot 1단위 [rad] (≈1.8°)

FPS = 15                     # 녹화(저장) 속도
SUB = 3                      # 따라가기는 녹화의 3배(45 Hz)로 → 덜 굼뜨게 (12-08)
MATCH_TOL = 4 * U            # 리더-팔로워 관절 차이가 전부 이 안이면 시작
JUMP = 12 * U                # 리더가 한 프레임에 이보다 많이 움직이면 = 놓침 → 멈춤
STEP = 12 * U                # 팔로워에 보내는 값은 직전보다 프레임당 이만큼까지만 (≈ 초당 180단위, 6 은 굼떴음)
DEEP = 1.4                   # 찍어 둔 3→4 내려가기의 이 배보다 깊으면 멈춤 (트레이 바닥 보호)
GRIP_OPEN = lerobot_to_rad('gripper', 56.0)   # 칸 위에서 딱 맞음 (12-08), --open 으로 조정
GRIP_FIRM = lerobot_to_rad('gripper', 10.0)


def to_rad(q):
    """{LeRobot 이름: 값} → {ROS 이름: rad}."""
    return {JOINTS[m]: lerobot_to_rad(m, v) for m, v in q.items() if m in JOINTS}


def depth(q, p3, p4):
    """찍어 둔 3→4(내려가기) 방향으로 얼마나 내려갔나 (0 = 칸 위, 1 = 4번 높이).
    p4 = None (12-18: 칸 위까지 3점만 찍은 경로, 예 pick_slot3) → 0 (깊이 검사 없음, 사람이 리더로 조심)."""
    if p4 is None:
        return 0.0
    v = {m: p4[m] - p3[m] for m in DOWN}
    vv = sum(x * x for x in v.values()) or 1e-9
    return sum((q[m] - p3[m]) * v[m] for m in DOWN) / vv


def up_from(q, p3, p4):
    """q 에서 위로 빼기: 내려간 만큼만 3→4 의 반대로 되돌림 (좌우·회전은 그대로).
    p4 = None: 내려가기 관절(들기·팔꿈치·손목)만 p3 값으로 (좌우·회전은 그대로) = 칸 위 높이로 똑바로."""
    if p4 is None:
        out = dict(q)
        for m in DOWN:
            out[m] = p3[m]
        return out
    f = max(0.0, depth(q, p3, p4))
    out = dict(q)
    for m in DOWN:
        out[m] = q[m] - f * (p4[m] - p3[m])
    return out


BLEND = 1.5                  # 클러치 오차를 이 시간[s] 동안 0 으로 줄임 (D35)


def clutch(base, l0, lq, k=1.0):
    """팔로워 목표 = 리더 - k·(시작 순간 리더와 base 의 차이). 팔 관절만.
    k=1: 시작 순간 정확히 base (튀지 않음). k 를 1→0 으로 천천히 줄이면 리더와 1:1 로 돌아옴 (끝까지 내려갈 수 있음)."""
    return {m: lq[m] - k * (l0[m] - base[m]) for m in ARM}


def blend_k(t):
    return max(0.0, 1.0 - t / BLEND)


def follow_step(sent, target, step=STEP):
    """보낼 다음 팔 자세: 목표 쪽으로 관절마다 step 까지만."""
    return {m: sent[m] + max(-step, min(step, target[m] - sent[m])) for m in ARM}


def jumped(prev, cur):
    return max(abs(cur[m] - prev[m]) for m in ARM) > JUMP


def matched(diff):
    return all(abs(diff[m]) < MATCH_TOL for m in ARM)


class Grip:
    """리더 그리퍼 열림·닫힘 값으로 문턱을 정함. 닫힌 쪽 35% 를 넘게 쥐면 '쥠'."""
    def __init__(self, g_open, g_closed):
        self.close_at = g_closed + (g_open - g_closed) * 0.35
        self.sign = 1 if g_open > g_closed else -1
        self.ok = abs(g_open - g_closed) > 0.1

    def closed(self, g):
        return self.sign * (g - self.close_at) < 0


def units(rad):
    """화면 표시용: rad → LeRobot 단위 (1 ≈ 1.8°)."""
    return rad / U
