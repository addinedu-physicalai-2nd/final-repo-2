"""팔 동작 계산 (ROS 없음, 테스트 가능). arm_node(ros2_control) 가 쓴다.

예전 arm_server.py(LeRobot) 의 규칙을 그대로 옮김 (scripts/tray_teach.py·arm_server.py 와 같은 숫자):
  - 저장된 경로 → 점마다 (자세, 천천히?) + 꽉 쥐기 표시 (tray_teach.build)
  - 쥐기/열기가 바뀌는 점: 팔을 먼저 그 자리에 세우고 → 그리퍼만 바꾸고 → 1초 기다림 (grip_step·settle)
  - 놓을 때는 0.4초에 걸쳐 스르르 열기 (open_ramp)
  - 경계(±100)를 넘어 한 바퀴 돌 위험이면 거부 (wrap_risk), 직접 자세는 찍어 둔 범위 ± 3 단위 안만 (envelope)
  - "제자리로": 찍어 둔 길의 가장 가까운 점부터 home 까지 (home_path)
단위는 LeRobot (팔 −100~100, 그리퍼 0~100). 라디안 변환은 joint_units.
"""
import json
import math
import os

from mobile_robot_arm.joint_units import JOINTS, lerobot_to_rad

FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
MOTORS = ARM + ['gripper']
NAMES = [JOINTS[m] for m in MOTORS]       # joint1..joint5, gripper_joint_1

VEL_NORMAL, VEL_FINE = 20.0, 5.0          # 단위/s (tray_teach)
MIN_SEG = 0.6                             # 구간 최소 시간 [s]
GRIP_FIRM = 10.0                          # 꽉 쥐기: 공구보다 훨씬 안쪽 값을 보내 최대 힘으로
GRIP_OPEN = 58.0
GRIP_OPEN_SEC = 0.4                       # 놓을 때 스르르 여는 시간
GRIP_SETTLE = 1.0                         # 쥐기/열기 뒤 기다림
HOME_TOL = 10.0                           # home 판정 (관절마다)
FLIP, MAX_JUMP = 70.0, 120.0              # 경계 넘음 판정 (tray_teach.wrap_risk)
DIRECT_MARGIN, JOINT_HARD, CLAMP_TOL = 3.0, 98.5, 1.2
# pan 만 정면(+100)까지 (D26): ros2_control 은 LeRobot 처럼 0~4095 로 자르지 않고, 모터는 확장 위치 모드라 경계를 넘어 돎
# (로보티즈 URDF 도 joint1 ±2π). 전원이 경계 너머에서 꺼졌다 켜지면 한 바퀴 틀리게 읽힘 → home_path 가 저장 경로와
# 멀다고 거부(HOME_NEAR), run 도 시작점이 멀면 거부 → 손으로 돌려 놓기. 나머지 관절은 그대로 ±98.5.
PAN_HARD = 103.0


def hard(m):
    return PAN_HARD if m == 'shoulder_pan' else JOINT_HARD
HOME_NEAR = 25.0
SETUP_REACH = 60.0                        # 보정 도구(give_sweep)가 give 자세에서 갈 수 있는 최대 (arm_server 와 같음)


def load(path=FILE):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def firm(q):
    return q['gripper'] <= GRIP_FIRM + 0.5


def build(pts, reverse=False, start_closed=False):
    """저장된 점 → [(자세 dict, 천천히?)]. grip='close' 부터 'open' 전까지 그리퍼 = GRIP_FIRM (tray_teach.build)."""
    closed, qs = start_closed, []
    for w in pts:
        g = w.get('grip')
        if g == 'close':
            closed = True
        elif g == 'open':
            closed = False
        q = dict(w['q'])
        if closed:
            q['gripper'] = GRIP_FIRM
        elif g == 'open':
            q['gripper'] = max(q['gripper'], GRIP_OPEN)
        qs.append((q, bool(w.get('slow', False))))
    return qs[::-1] if reverse else qs


def load_path(d, name, reverse=False, holding=False):
    """arm_server.load_path: 쥐기 표시가 있는 경로를 거꾸로 돌릴 땐 시작이 '빈손'이 아님."""
    w = d.get(name)
    if not w:
        return None
    has_grip = any(p.get('grip') for p in w)
    return build(w, reverse=reverse, start_closed=holding and not (reverse and has_grip))


def home_pose(d):
    for name in ('cycle', 'pick_slot1', 'pick_slot2', 'pick_driver', 'pick'):
        if d.get(name):
            return d[name][0]['q']
    for v in d.values():
        if v:
            return v[0]['q']
    return None


def at_home(q, d):
    h = home_pose(d)
    return h is not None and max(abs(q[m] - h[m]) for m in ARM) < HOME_TOL


def wrap_risk(cur, target):
    bad = []
    for m in ARM:
        c, t = cur[m], target[m]
        if abs(t - c) > MAX_JUMP or (c * t < 0 and min(abs(c), abs(t)) > FLIP):
            bad.append(f'{m} 지금 {c:+.0f} → 목표 {t:+.0f}')
    return bad


def envelope(d, cur=None):
    """give_grid·give 자세(+지금 자세) 상자 ± DIRECT_MARGIN, |관절| ≤ hard(관절). 없으면 None.
    칸 경로(pick_*)의 점도 넣음 (D55): 칸 위보다 조금 위·들고 있는 자세처럼 찍어 둔 칸 경로 근처를 계산해서 보낼 때.
    여전히 '찍어 둔 자세들의 범위' 안만 (관절마다 가장 작은~가장 큰 값 ± 3)."""
    ref = [w['q'] for w in d.get('give_grid', [])] + [w['q'] for w in d.get('give', [])]
    if not ref:
        return None
    ref += [w['q'] for n, pts in d.items() if n.startswith('pick_') and isinstance(pts, list) for w in pts if 'q' in w]
    if cur is not None:
        ref.append(cur)
    return {m: (max(-hard(m), min(q[m] for q in ref) - DIRECT_MARGIN),
                min(hard(m), max(q[m] for q in ref) + DIRECT_MARGIN)) for m in ARM}


def setup_envelope(d, cur):
    """보정 도구용 (arm_server.setup_envelope): give 자세 ± SETUP_REACH (pan·roll 은 ±3), |관절| ≤ hard(관절)."""
    if not d.get('give'):
        return None
    g = d['give'][0]['q']
    out = {}
    for m in ARM:
        r = 3.0 if m in ('shoulder_pan', 'wrist_roll') else SETUP_REACH
        out[m] = (max(-hard(m), min(g[m], cur[m]) - r), min(hard(m), max(g[m], cur[m]) + r))
    return out


def direct_path(d, cur, waypoints, grip_cmd, setup=False):
    """계산한 자세들 → path. 범위 밖이면 (None, 이유). 살짝 넘은 건 범위 끝으로 자름 (arm_server.direct_path).
    waypoints: [(팔 5개 dict, 그리퍼 또는 None, 천천히?)]. 그리퍼 None = 지금 목표 그대로. setup = 보정 도구 범위."""
    env = setup_envelope(d, cur) if setup else envelope(d, cur)
    if env is None:
        return None, 'give_grid / give 경로가 없음'
    path = []
    for q5, g, slow in waypoints:
        bad = [m for m in ARM if not env[m][0] - CLAMP_TOL <= q5[m] <= env[m][1] + CLAMP_TOL]
        if bad:
            return None, '범위 밖 자세 거부: ' + ', '.join(f'{m}={q5[m]:.1f}' for m in bad)
        q = {m: max(env[m][0], min(env[m][1], q5[m])) for m in ARM}
        q['gripper'] = grip_cmd if g is None else g
        path.append((q, slow))
    return path, ''


def home_path(d, cur, grip_cmd, seq_name='cycle', support_end=6):
    """지금 자세에서 home 까지 찍어 둔 길 (arm_server.home_path). (path, '') / (None, 'already' 또는 이유)."""
    if at_home(cur, d):
        return None, 'already'
    held = grip_cmd is not None and grip_cmd <= GRIP_FIRM + 0.5
    cands = []
    picks = [n for n in d if n.startswith('pick_') and d[n]]
    if held:
        cands = [(f'{n} 거꾸로 (공구 넣기)', build(d[n], reverse=True)) for n in picks]
        if not cands:
            return None, '공구를 쥐고 있어서 그냥은 못 돌아가요. 손으로 받아 주세요.'
    else:
        if d.get('release'):
            cands.append(('release', build(d['release'])))
        if d.get(seq_name) and len(d[seq_name]) > support_end:
            cands.append((f'{seq_name} 됐어 구간', build(d[seq_name])[support_end:]))
        cands += [(f'{n} 거꾸로', build(d[n], reverse=True)) for n in picks]
    best = None
    for name, path in cands:
        for i, (q, _) in enumerate(path):
            dist = max(abs(q[m] - cur[m]) for m in ARM)
            if best is None or dist < best[0]:
                best = (dist, name, path[i:])
    if best is None:
        return None, '돌아갈 길(release / cycle / pick_*)이 저장돼 있지 않아요.'
    if best[0] > HOME_NEAR:
        return None, f'찍어 둔 길과 너무 멀어서 못 돌아가요 (가장 가까운 점과 {best[0]:.0f} 단위). 손으로 home 근처로 옮겨 주세요.'
    if held:
        return best[2], ''
    return [(dict(q, gripper=max(q['gripper'], GRIP_OPEN)), slow) for q, slow in best[2]], ''


def plan(cur, path, grip_cmd, speed=1.0):
    """경로 → 실행 단계 [('traj', [(자세, 도착 s)]), ('grip', 자세, 초), ('wait', 초)].
    arm_server.run 과 같은 순서: 쥐기/열기가 바뀌는 점은 그리퍼를 그대로 둔 채 팔을 세우고(traj 끝) →
    그리퍼만 바꾸고(열기는 GRIP_OPEN_SEC 에 걸쳐, 쥐기는 바로) → GRIP_SETTLE 기다림.
    꽉 쥐는 구간에선 traj 의 그리퍼가 처음부터 GRIP_FIRM (보간하면 출발 순간 힘이 빠짐, tray_teach.blend)."""
    speed = max(0.1, speed)
    steps, seg, t = [], [], 0.0
    prev = dict(cur, gripper=grip_cmd if grip_cmd is not None else cur['gripper'])
    for q, slow in path:
        change = firm(prev) != firm(q)
        target = dict(q, gripper=prev['gripper']) if change else dict(q)
        d = max(abs(target[m] - prev[m]) for m in ARM)
        t += max(MIN_SEG, d / (VEL_FINE if slow else VEL_NORMAL)) / speed
        seg.append((target, round(t, 3)))
        if change:
            steps.append(('traj', seg))
            steps.append(('grip', dict(q), 0.0 if firm(q) else GRIP_OPEN_SEC))
            steps.append(('wait', GRIP_SETTLE))
            seg, t = [], 0.0
        prev = dict(q)
    if seg:
        steps.append(('traj', seg))
    return steps


def to_rad(q):
    """LeRobot 자세 dict → [joint1..5, gripper_joint_1] rad."""
    return [lerobot_to_rad(m, q[m]) for m in MOTORS]


def check_limits(path):
    """어떤 목표도 |관절| ≤ hard(관절) + CLAMP_TOL (엔코더 경계 D11, pan 은 D26). 문제 관절 이름 목록."""
    return sorted({m for q, _ in path for m in ARM if abs(q[m]) > hard(m) + CLAMP_TOL})


def dist(a, b):
    return max(abs(a[m] - b[m]) for m in ARM)


def sanitize(x):
    return None if x is None or (isinstance(x, float) and math.isnan(x)) else x


# ---------- 모방학습 정책에 팔 빌려주기 (D40) ----------
def slice_path(path, start=1, end=0):
    """경로의 start 번 점부터 end 번 점까지 (1부터, end 0 = 끝까지). 예: pick_slot2 를 칸 위(3번)까지만 = start 1, end 3."""
    s = max(0, int(start or 1) - 1)
    e = int(end or 0)
    return path[s:e] if e > 0 else path[s:]


def lend_refusal(state, busy, kind=''):
    """정책 노드에 팔을 빌려줄 수 없는 이유 ('' = 빌려줌). 칸 위(p3)에서 힘을 유지한 채(holding) 서 있을 때,
    또는 정책이 쓰던 중에 거둬 가서 멈춘 상태(stopped, kind=policy)일 때 = 정책 노드가 정리(열고 칸 위로)할 수 있게 (12-09 실기)."""
    if busy:
        return '아직 움직이는 중'
    if state == 'moving_policy':
        return '이미 정책이 팔을 쓰는 중'
    if state == 'stopped' and kind == 'policy':
        return ''
    if state != 'holding':
        return f'지금({state})은 빌려줄 수 없음: 칸 위에서 힘을 유지한 채(holding)여야 함'
    return ''


def lend_grip_cmd(grip_pos):
    """돌려받을 때의 그리퍼 기억값: 덜 열려 있으면(공구를 쥠) 꽉(GRIP_FIRM) 그대로, 아니면 연 값."""
    return GRIP_FIRM if grip_pos < GRIP_OPEN - 4 else GRIP_OPEN


def held(state, kind, grip_cmd):
    """경로를 '쥐고 있음'(닫힌 그리퍼)으로 시작할까. 예전엔 holding 이면 늘 그랬음.
    정책이 빈손으로 끝나 칸 위에서 열린 채 holding 이면 아님 → 좌표로 다시 집을 때 열린 채 내려감 (D40)."""
    if state != 'holding':
        return False
    if kind == 'policy':
        return grip_cmd is not None and grip_cmd <= GRIP_FIRM + 0.5
    return True
