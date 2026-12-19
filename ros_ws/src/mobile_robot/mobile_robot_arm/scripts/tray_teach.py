#!/usr/bin/env python3
"""tray_teach.py v2 - OMX 받침 트레이 떼기/붙이기 (LeRobot v0.4.4, 웨이포인트 티칭 & 재생)

  python tray_teach.py teach cycle           # 떼기~붙이기 전체를 한 경로로 저장 (이름은 자유)
  python tray_teach.py teach pick            # 리더로 움직이며 웨이포인트를 순서대로 저장 (떼기 경로)
        Enter      = 지금 자세를 다음 웨이포인트로 저장 (보통 속도로 이동)
        s + Enter  = 저장 + 이 점까지는 천천히 이동 (거치대 근처 구간)
        u + Enter  = 마지막 웨이포인트 취소
        q + Enter  = 끝내고 파일에 저장
  python tray_teach.py list                  # 저장된 경로 보기
  python tray_teach.py play pick [--step] [--speed 0.5]      # 떼기
  python tray_teach.py play place [--step] [--speed 0.5]     # 붙이기 (따로 teach 안 했으면 pick 을 거꾸로)
  python tray_teach.py play pick place       # 떼기 → (Enter) → 붙이기 한 번에 (트레이 든 채 재연결 금지)
  python tray_teach.py go pick 3             # pick 의 3번 웨이포인트로 이동
  python tray_teach.py nudge pick 3 wrist_flex 4   # 3번 점을 고쳐서 이동+저장
  python tray_teach.py teach cycle --keep 6  # 1~6번은 두고 7번부터 다시 저장
  python tray_teach.py teach pick_slot1 give release   # 이어 찍기: n=다음 경로 (팔 힘 유지)
  python tray_teach.py retake cycle 5        # 5번 점을 리더로 다시 잡기
  python tray_teach.py add cycle 5           # 5번 뒤에 새 점 넣기 (리더로)
  python tray_teach.py del cycle 5           # 5번 점 지우기
  python tray_teach.py slow cycle 5 on       # 5번 점까지 천천히 (off 면 보통)
  python tray_teach.py grip pick_slot1 4 close   # 4번 점부터 꽉 쥐기 (open = 여기서 열기, none = 표시 지우기)
  teach 중 입력: c = 저장 + 여기서 꽉 쥐기 (그 뒤로는 리더 그리퍼와 상관없이 최대 힘), o = 저장 + 여기서 열기
  python tray_teach.py off                   # 팔 힘 빼기 (팔이 떨어지니 손으로 받칠 것)

Ctrl+C, play 종료, teach 종료: home 이면 팔 힘을 빼고, 아니면 그 자리에서 힘 유지 (떨어져 부딪히지 않게). off 는 home 이 아니면 확인을 받는다.
go / nudge 는 자세를 확인할 수 있게 힘을 유지한다.

값 단위는 lerobot-teleoperate 기본값: 팔 -100~100 (1 ≈ 1.8°), 그리퍼 0~100.
lerobot-teleoperate 가 켜져 있으면 포트가 겹치므로 끄고 실행한다.
"""
import argparse
import json
import math
import os
import queue
import sys
import threading
import time

from lerobot.robots.omx_follower import OmxFollower, OmxFollowerConfig

FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)
MOTORS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
ARM = MOTORS[:-1]
VEL_NORMAL, VEL_FINE = 20.0, 5.0             # 단위/초 (약 36°/s, 9°/s), 가장 많이 움직이는 모터 기준
HZ = 50
# 꽉 쥐기: 그리퍼에 공구에 닿은 위치보다 훨씬 안쪽 값을 보내 최대 힘(전류 제한)으로 쥐게 한다.
# 리더 값(=닿은 위치)을 그대로 보내면 도착한 셈이라 거의 힘을 안 씀 (2026-11-27 측정: 목표 10 → 600 mA)
GRIP_FIRM = 10.0
GRIP_HOLD_MA = 350   # 공구를 쥔 채 '멈춰 기다릴 때'(내밀고 대기) 전류 [mA]. 움직일 때는 최대(Current_Limit)
                     # 이유: 최대로 계속 쥐면 30초에 26→33°C (2026-11-27 측정, 한계 70°C), 플라스틱 기어 마모
GRIP_OPEN = 58.0     # o 점에서 열 위치. o 를 누른 순간 팔로워는 아직 쥔 채라 저장된 값(≈47)은 닫힌 값이다


class GripCurrent:
    """그리퍼 전류 목표(Goal_Current, RAM). full = Current_Limit(EEPROM, 전원 켤 때 기본값), hold = GRIP_HOLD_MA.
    못 읽거나 못 쓰면 조용히 꺼진다 (예전처럼 항상 full)."""
    def __init__(self, r):
        self.r, self.ok, self.mode = r, False, None
        try:
            self.full_ma = int(r.bus.read('Current_Limit', 'gripper', normalize=False))
            self.hold_ma = min(GRIP_HOLD_MA, self.full_ma)
            self.ok = True
            self.full()
            print(f'  그리퍼 전류: 쥐기 {self.full_ma} mA → 버티기 {self.hold_ma} mA')
        except Exception as e:
            print('  그리퍼 전류 조절 안 함 (못 읽음):', e)

    def _set(self, ma, mode):
        if not self.ok or self.mode == mode:
            return
        try:
            self.r.bus.write('Goal_Current', 'gripper', ma, normalize=False)
            self.mode = mode
        except Exception as e:
            print('  그리퍼 전류 쓰기 실패:', e)

    def full(self):
        self._set(self.full_ma if self.ok else 0, 'full')

    def hold(self):
        self._set(self.hold_ma if self.ok else 0, 'hold')


def load():
    if os.path.exists(FILE):
        with open(FILE) as f:
            return json.load(f)
    return {}


def save(d):
    with open(FILE, 'w') as f:
        json.dump(d, f, indent=1, ensure_ascii=False)


def build(pts, reverse=False, start_closed=False):
    """저장된 점 → [(보낼 자세, 천천히?)].
    grip='close' 점부터 grip='open' 점 전까지는 그리퍼를 GRIP_FIRM 으로 (꽉 쥐기).
    start_closed: 경로 시작 때 이미 쥐고 있는지 (give·release 처럼 들고 시작하는 경로).
    reverse: 거꾸로. 쥐기 상태는 앞 방향으로 계산한 뒤 뒤집으므로, 쥔 자리에서 열려 공구를 내려놓는다."""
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
            q['gripper'] = max(q['gripper'], GRIP_OPEN)   # 저장값은 쥔 채 찍힌 값 → 실제로 열기
        qs.append(q)
    if not reverse:
        return [(q, w['slow']) for q, w in zip(qs, pts)]
    qs, pts = qs[::-1], pts[::-1]
    return [(qs[0], False)] + [(qs[i], pts[i - 1]['slow']) for i in range(1, len(pts))]


def path(d, name, start_closed=False):
    """[(자세, 천천히?)...]  place 가 없으면 pick 을 거꾸로 (구간 속도도 같이 뒤집음)."""
    if name in d:
        return build(d[name], start_closed=start_closed)
    if name == 'place' and 'pick' in d:
        return build(d['pick'], reverse=True)
    sys.exit(f'저장된 경로가 없습니다: {name}')


def mark(k):
    """teach 입력 → (천천히?, grip). c = 여기서 꽉 쥐기, o = 여기서 열기 (둘 다 천천히)"""
    return k in ('s', 'c', 'o'), {'c': 'close', 'o': 'open'}.get(k)


def point(r, k):
    slow, grip = mark(k)
    w = {'q': now(r), 'slow': slow}
    if grip:
        w['grip'] = grip
    return w


def tag(w):
    return (' (천천히)' if w['slow'] else '') + {'close': ' [꽉 쥐기]', 'open': ' [열기]'}.get(w.get('grip'), '')


LEADER_WRIST = 0.0   # 12-18 --leader-wrist: 리더 손목을 이만큼[단위] 더 돌린 것으로 읽음 (팔로워 집게만 돌아감, 저장값은 팔로워 실제 자세)
_woff = [0.0]        # 지금 더하는 양: 켤 때 한 번에 돌지 않게 초당 60단위(90° 에 약 0.8초)로


def leader_action(t, closed):
    act = t.get_action()
    step = 60.0 / HZ
    _woff[0] += max(-step, min(step, LEADER_WRIST - _woff[0]))
    if _woff[0]:
        act['wrist_roll.pos'] = max(-95.0, min(95.0, float(act['wrist_roll.pos']) + _woff[0]))
    if closed:
        act['gripper.pos'] = GRIP_FIRM                 # 꽉 쥐는 중에는 리더 그리퍼 대신 최대 힘으로
    return act


def closed_after(pts):
    g = [w.get('grip') for w in pts if w.get('grip')]
    return bool(g) and g[-1] == 'close'


# 모터 자체 속도 상한 (Dynamixel Profile_Velocity, RAM, 1 = 0.229 rpm). 소프트웨어가 아무리 큰 목표를 보내도
# 모터가 이보다 빨리 돌지 않는다 → 경계를 넘어 한 바퀴 도는 사고가 나도 천천히 돌아 손쓸 시간이 생김.
# 우리 제일 빠른 이동: VEL_NORMAL 20 단위/s × 속도 1.5 × 곡선 최고 π/2 ≈ 47 단위/s ≈ 14 rpm → 상한은 그 2배 남짓
PROFILE_RPM = 30.0


def apply_profile(r, rpm=PROFILE_RPM, skip=()):
    """팔 관절(그리퍼 제외)에 속도 상한. 못 쓰면 경고만 (예전처럼 무제한).
    skip: 상한을 풀 관절 (12-18: 리더로 따라갈 때 손목 회전만 굼뜸 — teleoperate(상한 없음)는 빠름 → 따라가기에선 wrist_roll 뺌)"""
    raw = int(round(rpm / 0.229))
    try:
        for m in skip:
            r.bus.write('Profile_Velocity', m, 0, normalize=False)     # 0 = 상한 없음 (teleoperate 와 같음)
        for m in [x for x in ARM if x not in skip]:
            r.bus.write('Profile_Velocity', m, raw, normalize=False)
        got = int(r.bus.read('Profile_Velocity', ARM[0], normalize=False))
        print(f'  모터 속도 상한: {got * 0.229:.0f} rpm (팔 관절)')
    except Exception as e:
        print('  ⚠ 모터 속도 상한을 못 걸었음 (소프트웨어 제한만):', e)


FOLLOW_FREE = ('wrist_roll',)   # 리더로 따라갈 때(teach·retake·arm_grip) 속도 상한을 풀 관절. 이음매까지 177° 라 한 바퀴 사고 위험 낮음


def follower(a, skip=()):
    # 끝나거나 Ctrl+C 해도 팔이 힘을 유지 (트레이를 든 채 떨어지지 않게)
    r = OmxFollower(OmxFollowerConfig(port=a.follower_port, id=a.follower_id, disable_torque_on_disconnect=False))
    r.connect()
    apply_profile(r, skip=skip)
    return r


def release(r):
    """팔 힘을 빼고 연결 종료."""
    for _ in range(3):                                 # Ctrl+C 가 통신 중간에 끊었을 수 있어 몇 번 재시도
        try:
            r.bus.disable_torque()
            break
        except Exception as e:
            print('  힘 빼기 재시도:', e)
            time.sleep(0.1)
    try:
        r.config.disable_torque_on_disconnect = True
        r.disconnect()
    except Exception:
        pass
    print('팔 힘 OFF')


HOME_TOL = 10.0      # home 자세와 관절 차이가 모두 이 안이면 'home 에 있음' (≈18°)


def home_pose(d=None):
    """쉬는 자세(home). 경로들의 첫 점 = home 으로 찍었음 (cycle 우선)."""
    d = d if d is not None else load()
    for name in ('cycle', 'pick_driver', 'pick'):
        if d.get(name):
            return d[name][0]['q']
    for v in d.values():
        if v:
            return v[0]['q']
    return None


def at_home(q, d=None):
    h = home_pose(d)
    return h is not None and max(abs(q[m] - h[m]) for m in ARM) < HOME_TOL


def safe_end(r, d=None, grip=None):
    """끝낼 때: home 이면 힘을 빼고, 아니면 그 자리에 세운 채 힘 유지 (힘이 빠지면 팔이 떨어져 부딪힘).
    grip: 꽉 쥐던 중이면 그 값으로 계속 쥔다."""
    try:
        q = now(r)
    except Exception as e:
        print('  자세를 못 읽음 → 힘 유지:', e)
        return
    if at_home(q, d):
        release(r)
        return
    if grip is not None:
        q['gripper'] = grip
    try:
        r.send_action({f'{m}.pos': v for m, v in q.items()})   # 지금 자리에 세우기
        r.disconnect()                                        # disable_torque_on_disconnect=False → 힘 유지
    except Exception:
        pass
    print('팔이 home 이 아니라서 힘을 유지합니다 (그냥 빼면 떨어져 부딪힘).\n'
          '  robot 을 다시 켜고 "핑키야, 제자리로 가" (찍어 둔 길로 home)\n'
          '  또는 손으로 받치고 힘 빼기: python tray_teach.py off')


def now(r):
    # 모터만 읽음 (카메라가 붙은 팔로워에서 get_observation 은 카메라가 늦으면 예외 → 내려놓기·힘 처리가 멈춤, D29 검토)
    bus = getattr(r, 'bus', None)
    if bus is None:                                    # 테스트용 가짜 팔
        o = r.get_observation()
        return {m: round(float(o[f'{m}.pos']), 2) for m in MOTORS}
    o = bus.sync_read('Present_Position')
    return {m: round(float(o[m]), 2) for m in MOTORS}


# ±100 = ±180°. 관절이 이 경계를 넘어가 있으면(힘 빠진 사이 손으로 밀리거나 처져서) 값이 +100 ↔ -100 으로 뒤집히고,
# 거기서 원래 자세로 가라고 하면 모터는 반대 방향으로 거의 한 바퀴를 돈다 → 전선이 감김 (2026-11-27 실제로 겪음)
EDGE = 85.0          # 이보다 바깥에 저장하면 경고
FLIP = 70.0          # 지금 값과 목표가 부호가 반대이고 둘 다 이보다 크면 '경계를 넘은 것'으로 봄
MAX_JUMP = 120.0     # 한 번에 이보다 크게(약 216°) 돌아야 하면 무조건 거부


def wrap_risk(cur, target):
    """경계를 넘어 한 바퀴 돌 위험이 있는 관절 목록. 비어 있으면 안전."""
    bad = []
    for m in ARM:
        c, t = cur[m], target[m]
        if abs(t - c) > MAX_JUMP or (c * t < 0 and min(abs(c), abs(t)) > FLIP):
            bad.append(f'{m} 지금 {c:+.0f} → 목표 {t:+.0f}')
    return bad


def warn_edge(q):
    near = [f'{m}={q[m]:+.0f}' for m in ARM if abs(q[m]) > EDGE]
    if near:
        print(f'  ⚠ 경계(±100=±180°) 가까움: {", ".join(near)}. 힘이 빠지면 경계를 넘어가 다음 이동 때 한 바퀴 돌 수 있음.'
              f' 가능하면 안쪽 자세로 다시 저장하세요.')


def firm(q):
    return q['gripper'] <= GRIP_FIRM + 0.5


GRIP_OPEN_SEC = 0.4  # 놓을 때 그리퍼를 이 시간에 걸쳐 스르르 연다 (탁 열면 공구가 튐)
GRIP_SETTLE = 1.0    # 쥐기/열기가 바뀌는 점에서 그리퍼가 다 닫히거나(열리거나) 기다리는 시간(초). 안 기다리면 덜 쥔 채 들어올림


def grip_change(prev, q):
    """prev → q 에서 쥐기 상태가 바뀌면 True (그 점에 도착한 뒤 GRIP_SETTLE 만큼 기다린다)."""
    return prev is not None and firm(prev) != firm(q)


def settle(r, target, tol=1.0, timeout=1.5, stop=lambda: False):
    """target 을 계속 보내며 팔 관절이 tol 안으로 들어올 때까지 기다림 (빨리 움직이면 팔이 목표보다 늦게 도착한다)."""
    t_end = time.time() + timeout
    while time.time() < t_end and not stop():
        r.send_action({f'{m}.pos': v for m, v in target.items()})
        cur = now(r)
        if max(abs(cur[m] - target[m]) for m in ARM) < tol:
            return
        time.sleep(1.0 / HZ)


def grip_step(prev, q):
    """쥐기/열기가 바뀌는 점: (그리퍼는 그대로 둔 채 갈 자세, 그다음 그리퍼만 바꾼 자세). 아니면 None.
    먼저 팔을 정확히 그 자리에 세운 뒤 쥐어야 손잡이를 제대로 감싼다."""
    if not grip_change(prev, q):
        return None
    before = dict(q)
    before['gripper'] = prev['gripper']
    return before, q


def open_ramp(r, q, g_from, sec=None):
    """팔은 q 에 세운 채 그리퍼만 g_from → q['gripper'] 로 sec 초에 걸쳐 (부드럽게 놓기)."""
    sec = GRIP_OPEN_SEC if sec is None else sec
    n = max(1, int(sec * HZ))
    for i in range(1, n + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * i / n)
        w = dict(q)
        w['gripper'] = g_from + (q['gripper'] - g_from) * s
        r.send_action({f'{m}.pos': v for m, v in w.items()})
        time.sleep(1.0 / HZ)


def blend(cur, target, s):
    """cur → target 사이 s(0~1) 자세. 꽉 쥐기 목표면 그리퍼는 보간하지 않고 처음부터 GRIP_FIRM.
    (보간하면 출발 순간 목표가 '지금 위치' = 공구에 막힌 위치라 힘이 거의 0 → 움직이며 살짝 풀림)"""
    out = {m: cur[m] + (target[m] - cur[m]) * s for m in MOTORS}
    if firm(target):
        out['gripper'] = target['gripper']
    return out


def move(r, target, vel, speed):
    cur = now(r)
    bad = wrap_risk(cur, target)
    if bad:
        raise SystemExit('이동 거부: 관절이 경계를 넘어 한 바퀴 돌 위험 → ' + ' / '.join(bad) +
                         '\n팔 힘을 뺀 상태(off)에서 손으로 그 관절을 목표 쪽으로 돌려 놓은 뒤 다시 실행하세요.')
    d = max(abs(target[m] - cur[m]) for m in ARM)
    sec = max(0.6, d / vel) / speed
    n = max(1, int(sec * HZ))
    print(f'  {sec:.1f}s (최대 {d:.1f} 단위 ≈ {d * 1.8:.0f}°)')
    for i in range(1, n + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * i / n)          # 부드럽게 출발/정지
        r.send_action({f'{m}.pos': v for m, v in blend(cur, target, s).items()})
        time.sleep(1.0 / HZ)
    time.sleep(0.2)


def teach(a, d):
    """teach A B C : 한 번 켜서 경로 여러 개를 이어 찍는다. n = 이 경로 끝, 다음 경로로 (팔 힘 유지)."""
    from lerobot.teleoperators.omx_leader import OmxLeader, OmxLeaderConfig
    names = list(a.args)
    # 리더 먼저: 리더가 안 꽂혀 있으면 팔로워에 손대기 전에 끝냄 (12-07: 팔로워만 힘이 들어간 채 멈춤)
    t = OmxLeader(OmxLeaderConfig(port=a.leader_port, id=a.leader_id))
    try:
        t.connect()
    except Exception as e:
        sys.exit(f'리더 팔 연결 안 됨 ({a.leader_port}): USB·전원 확인. 팔로워는 건드리지 않았습니다.\n  {e}')
    r = follower(a, skip=FOLLOW_FREE)                  # 리더 따라가기: 손목 회전은 상한 없이 (굼뜸)
    q = queue.Queue()
    threading.Thread(target=lambda: [q.put(l.strip()) for l in sys.stdin], daemon=True).start()
    held = False                                       # 앞 경로가 꽉 쥔 채 끝났으면 다음 경로도 쥔 채 시작
    done = []
    try:
        for idx, name in enumerate(names):
            keep = a.keep if idx == 0 else 0           # --keep 은 첫 경로에만
            pts = d.get(name, [])[:keep] if keep else []
            last = idx == len(names) - 1
            print(f'\n=== [{name}] ({idx + 1}/{len(names)}) ===')
            if keep:
                print(f'  1~{len(pts)}번은 그대로 두고 {len(pts) + 1}번부터 저장')
            print('  Enter=저장  s=천천히  c=저장+꽉 쥐기  o=저장+열기  u=취소  '
                  + ('q=끝' if last else f'n=이 경로 끝 → 다음 [{names[idx + 1]}] (팔 힘 유지)  q=전부 끝'))
            quit_all = False
            while True:
                closed = closed_after(pts) if any(w.get('grip') for w in pts) else held
                r.send_action(leader_action(t, closed))
                try:
                    k = q.get_nowait()
                except queue.Empty:
                    time.sleep(1.0 / HZ)
                    continue
                if k == 'q':
                    quit_all = True
                    break
                if k == 'n' and not last:
                    break
                if k == 'n':
                    print('  마지막 경로입니다. 끝내려면 q')
                    continue
                if k == 'u':
                    if len(pts) > keep:
                        pts.pop()
                    print(f'  취소 → {len(pts)}개')
                    continue
                pts.append(point(r, k))
                warn_edge(pts[-1]['q'])
                print(f'  {len(pts)}번 저장{tag(pts[-1])}: {pts[-1]["q"]}')
                if pts[-1].get('grip') == 'close':
                    print('  → 지금부터 팔로워가 꽉 쥡니다 (리더 그리퍼와 상관없이). 열려면 o')
            if pts:
                d[name] = pts
                save(d)
                done.append(f'{name} {len(pts)}개')
                print(f'  [{name}] {len(pts)}개 저장 → {FILE}')
            held = closed_after(pts) if any(w.get('grip') for w in pts) else held
            if quit_all:
                break
    except KeyboardInterrupt:
        print('\nCtrl+C (그 경로는 저장 안 됨)')
    finally:
        t.disconnect()
        safe_end(r, d, GRIP_FIRM if locals().get('closed', held) else None)     # home 이면 힘 빼기, 아니면 그 자리에서 힘 유지
    if done:
        print('저장: ' + ', '.join(done))


def capture(a, msg):
    """리더로 원격조작하다가 Enter(보통)/s(천천히) 를 누른 순간의 자세 하나를 돌려준다. q 면 None."""
    from lerobot.teleoperators.omx_leader import OmxLeader, OmxLeaderConfig
    # 리더 먼저: 리더가 안 꽂혀 있으면 팔로워에 손대기 전에 끝냄 (12-07: 팔로워만 힘이 들어간 채 멈춤)
    t = OmxLeader(OmxLeaderConfig(port=a.leader_port, id=a.leader_id))
    try:
        t.connect()
    except Exception as e:
        sys.exit(f'리더 팔 연결 안 됨 ({a.leader_port}): USB·전원 확인. 팔로워는 건드리지 않았습니다.\n  {e}')
    r = follower(a, skip=FOLLOW_FREE)                  # 리더 따라가기: 손목 회전은 상한 없이 (굼뜸)
    q = queue.Queue()
    threading.Thread(target=lambda: [q.put(l.strip()) for l in sys.stdin], daemon=True).start()
    print(msg + '  Enter=저장  s=저장(천천히)  c=꽉 쥐기  o=열기  q=취소')
    got = None
    try:
        while True:
            r.send_action(leader_action(t, False))
            try:
                k = q.get_nowait()
            except queue.Empty:
                time.sleep(1.0 / HZ)
                continue
            if k != 'q':
                got = point(r, k)
                warn_edge(got['q'])
            break
    except KeyboardInterrupt:
        print('\nCtrl+C')
    finally:
        t.disconnect()
        safe_end(r)
    return got


def edit(a, d):
    name, i = a.args[0], int(a.args[1])
    pts = d[name]
    if a.cmd == 'retake':
        w = capture(a, f'[{name}] {i}번을 다시 잡습니다.')
        if w:
            pts[i - 1] = w
    elif a.cmd == 'add':
        w = capture(a, f'[{name}] {i}번 뒤에 새 점을 넣습니다.')
        if w:
            pts.insert(i, w)
    elif a.cmd == 'del':
        pts.pop(i - 1)
    elif a.cmd == 'slow':
        pts[i - 1]['slow'] = a.args[2] == 'on'
    elif a.cmd == 'grip':
        v = a.args[2]
        if v in ('close', 'open'):
            pts[i - 1]['grip'] = v
        else:
            pts[i - 1].pop('grip', None)
    save(d)
    print(f'[{name}] {len(pts)}개:')
    for j, w in enumerate(pts, 1):
        print(f'  {j}{tag(w)} {w["q"]}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['teach', 'list', 'go', 'nudge', 'play', 'off', 'retake', 'add', 'del', 'slow', 'grip'])
    ap.add_argument('args', nargs='*')
    ap.add_argument('--step', action='store_true', help='웨이포인트마다 Enter 를 눌러야 다음으로 진행')
    ap.add_argument('--keep', type=int, default=0, help='teach: 앞의 N개 점은 남기고 그 뒤부터 새로 저장')
    ap.add_argument('--speed', type=float, default=1.0, help='속도 배율 (0.5 = 두 배 느리게)')
    ap.add_argument('--follower-port', default='/dev/omx_follower')
    ap.add_argument('--follower-id', default='omx_follower_arm')
    ap.add_argument('--leader-port', default='/dev/omx_leader')
    ap.add_argument('--leader-id', default='omx_leader_arm')
    ap.add_argument('--leader-wrist', type=float, default=0.0, help='리더 손목을 이 각도[°]만큼 더 돌린 것으로 읽음 (90 = 오픈암 트레이)')
    a = ap.parse_args()
    global LEADER_WRIST
    LEADER_WRIST = a.leader_wrist / 1.8              # ° → LeRobot 단위
    d = load()

    if a.cmd == 'list':
        for k, v in d.items():
            print(f'{k}: {len(v)}개')
            for i, w in enumerate(v, 1):
                print(f'  {i}{tag(w)} {w["q"]}')
        return
    if a.cmd == 'teach':
        teach(a, d)
        return
    if a.cmd in ('retake', 'add', 'del', 'slow', 'grip'):
        edit(a, d)
        return
    if a.cmd == 'play':
        paths, held = [], False                        # 앞 경로가 쥔 채 끝나면 다음 경로도 쥔 채 (play pick_driver give release)
        for n in a.args:
            paths.append(path(d, n, held))             # 없으면 여기서 먼저 멈춤
            if n in d and any(w.get('grip') for w in d[n]):
                held = closed_after(d[n])

    r = follower(a)
    if a.cmd == 'off':
        if not at_home(now(r), d):
            try:
                input('팔이 home 이 아닙니다. 힘을 빼면 떨어집니다. 손으로 받친 뒤 Enter (취소 Ctrl+C) ')
            except KeyboardInterrupt:
                print('\n취소: 힘 유지')
                r.disconnect()
                return
        release(r)
        return
    try:
        if a.cmd == 'go':
            move(r, d[a.args[0]][int(a.args[1]) - 1]['q'], VEL_NORMAL, a.speed)
        elif a.cmd == 'nudge':
            name, i, m, delta = a.args[0], int(a.args[1]) - 1, a.args[2], float(a.args[3])
            d[name][i]['q'][m] = round(d[name][i]['q'][m] + delta, 2)
            move(r, d[name][i]['q'], VEL_FINE, a.speed)
            save(d)
            print('수정+저장:', name, i + 1, d[name][i]['q'])
        elif a.cmd == 'play':
            prev = None                                # 앞 경로의 마지막 자세 (쥔 채 넘어왔는지)
            gc = GripCurrent(r)                        # play 는 계속 최대 (버티기 전류는 arm_server 가 멈춰 기다릴 때만)
            for k, (name, p) in enumerate(zip(a.args, paths)):
                if k > 0:
                    input(f'[{name}] 시작하려면 Enter ')
                for i, (q, slow) in enumerate(p, 1):
                    if a.step:
                        input(f'[{name} {i}/{len(p)}] Enter (멈추려면 Ctrl+C) ')
                    print(f'→ {name} {i}/{len(p)}{" 천천히" if slow else ""}')
                    gs = grip_step(prev, q)
                    if gs:                             # 팔부터 그 자리에 정확히 세우고 → 쥐기/열기 → 1초 기다림
                        move(r, gs[0], VEL_FINE if slow else VEL_NORMAL, a.speed)
                        settle(r, gs[0])
                        if not firm(q):                # 놓기: 스르르 열기
                            gc.full()
                            open_ramp(r, q, now(r)['gripper'])
                        else:
                            r.send_action({f'{m}.pos': v for m, v in q.items()})
                        time.sleep(GRIP_SETTLE)
                    else:
                        move(r, q, VEL_FINE if slow else VEL_NORMAL, a.speed)
                    prev = q
                print(f'{name} 완료')
    except KeyboardInterrupt:
        print('\nCtrl+C → 그 자리에서 정지')
        last = locals().get('prev')
        safe_end(r, d, GRIP_FIRM if last and firm(last) else None)
        return
    if a.cmd == 'play':
        last = locals().get('prev')
        safe_end(r, d, GRIP_FIRM if last and firm(last) else None)   # home 에서 끝나면 힘 빼기, 아니면 유지
    else:
        r.disconnect()                                 # go / nudge: 자세 확인용으로 힘 유지


if __name__ == '__main__':
    main()
