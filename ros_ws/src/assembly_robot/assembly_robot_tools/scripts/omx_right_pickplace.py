#!/usr/bin/env python3
"""OMX 오른팔: 플러그 집기 → M 에서 꽂기 → 완성품을 완성품 트레이에 꽂기 (ROS 2 Jazzy, IK)

티칭 파일 teach_right.yaml (omx_teach_record.py --arm right) 에서 사용하는 자세
  plug1~5_grip     : 플러그를 위에서 쥔 자세
  M_insert         : M 에서 끝까지 꽂은 자세 (M_insert_above 는 참고만, 위 경유점은 M_insert 에서 수직으로 계산)
  product1~5_place : 완성품을 완성품 트레이 칸에 꽂은 자세
나머지(위로 빠지는 점, 안전 높이)는 쥔 자세에서 '공구 방향 그대로 수직 이동' 으로 계산.

오른팔 joint4 0점 보정: 새 오른팔(2026-12 교체)은 모델과 같음 → 기본 0. 예전 기체처럼 180° 어긋나면 --j4-offset 3.1416

실행 (venv 끄고, 오른팔 팔로워가 떠 있는 같은 ROS_DOMAIN_ID 에서)
  python3 omx_right_pickplace.py --plan-only                       # 로봇 없이 경로 검사
  python3 omx_right_pickplace.py --mode lift --step                # 플러그 칸마다 집었다 같은 칸에 내려놓기
  python3 omx_right_pickplace.py --mode lift --plugs 3             # 3번 칸만
  python3 omx_right_pickplace.py --mode cell --plug 1 --product 5 --step
      플러그 1 집기 → M 위 → [Enter: 왼팔이 소켓 들고 M 에 있음] → 꽂기 → 깊이 확인
      → [r+Enter: 왼팔이 놓고 빠졌음] → 완성품 들기 → 완성품 5번 칸에 꽂기 → 놓기 → 홈
      완성품은 5 → 1 순서로 채움 (1축 가까이 돌아서 가는 길이 앞 번호 칸 위를 지나감)
  python3 omx_right_pickplace.py --mode deliver --plan-only        # 배달 시험 경로만 검사
  python3 omx_right_pickplace.py --mode deliver --step             # 완성품 1→5 차례로 집어서 deliver_drop 에서 놓기
  python3 omx_right_pickplace.py --mode deliver --products 3       # 3번 칸만
      티칭 product1~5_grip, deliver_drop 필요 (omx_teach_leader.py). 칸에서는 수직으로 쥐고 뽑은 뒤 드롭 자세까지 직선,
      놓고 나서 다음 칸 위까지 직선. 완성품 들고 갈 때는 매달린 완성품 바닥까지 트레이(남은 칸은 차 있음) 충돌 검사
칸 사이 이동: 칸 위로 수직 상승(공구를 수직으로 세움) → 1축에서 r_in(120 mm) 원으로 돌아서 → 목표 칸 위 → 수직 하강
"""
import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_left_pickplace import fk, ik, minjerk, LIMITS, ARM, GRIP, J1_AXIS, flush_stdin   # noqa: E402

# raw(로봇 /joint_states) ↔ 모델(URDF) 변환. 새 오른팔은 보정 없음 (예전 기체는 joint4 에 math.pi 였음)
OFF = np.array([0.0, 0.0, 0.0, 0.0, 0.0])
DOWN = np.array([0.0, 0.0, -1.0])


def to_model(q_raw):
    return np.asarray(q_raw, float) + OFF


def to_raw(q_model):
    return np.asarray(q_model, float) - OFF


class Pose:
    """티칭 자세 하나: 모델 관절값 q, 쥐는 점 G, 공구 방향 d (그대로 유지하며 수직 이동), 손목 회전 roll"""
    def __init__(self, name, q_model, grip):
        self.name, self.q, self.grip = name, np.asarray(q_model, float), grip
        self.G, x = fk(self.q)
        self.d = x / np.linalg.norm(x)
        self.roll = float(self.q[4])
        self.gd = self.d            # 집기·놓기 때 공구 방향 (plan 에서 수직으로 바꿀 수 있음)

    def tilt(self):
        return math.degrees(math.acos(max(-1.0, min(1.0, float(-self.d[2])))))


def load_teach(path):
    import yaml
    with open(path) as f:
        data = yaml.safe_load(f)

    def get(name, required=True):
        e = data.get(name)
        if e is None:
            if required:
                sys.exit(f'{path} 에 {name} 이 없음')
            return None
        return Pose(name, to_model([e['joints_rad'][j] for j in ARM]), e.get('gripper_rad'))

    # 손목 회전(joint5): 모델 한계 ±90° 보다 실제 티칭이 더 돌아가 있으면 한계를 넓힘 (안 그러면 IK 가 잘라서 그리퍼 방향이 바뀜)
    j5 = [abs(e['joints_rad']['joint5']) for e in data.values() if isinstance(e, dict) and 'joints_rad' in e]
    LIMITS[4] = [-max(1.57, max(j5) + 0.05), max(1.57, max(j5) + 0.05)]
    plugs = [get(f'plug{i}_grip') for i in range(1, 6)]
    prods = [get(f'product{i}_place') for i in range(1, 6)]
    m = get('M_insert')
    return plugs, m, prods


def load_deliver(path):
    """배달 시험용 자세: product1~5_grip (완성품 트레이에서 쥔 자세), deliver_drop (빅핑키 트레이 위 놓는 자세)"""
    import yaml
    with open(path) as f:
        data = yaml.safe_load(f)

    def get(name):
        e = data.get(name)
        if e is None:
            sys.exit(f'{path} 에 {name} 이 없음 (omx_teach_leader.py 로 티칭)')
        return Pose(name, to_model([e['joints_rad'][j] for j in ARM]), e.get('gripper_rad'))

    grips = [get(f'product{i}_grip') for i in range(1, 6)]
    # 쥐는 높이: 티칭마다 깊이가 달라서(1·2번이 얕음) 가장 깊게 잡은 칸 높이로 맞춤
    zmin = min(float(p.G[2]) for p in grips)
    for p in grips:
        if p.G[2] - zmin > 0.0005:
            print(f'  (참고) {p.name}: 쥐는 높이 {p.G[2] * 1000:.1f} → {zmin * 1000:.1f} mm (가장 깊은 칸에 맞춤)')
        p.G = np.array([p.G[0], p.G[1], zmin])
    return grips, get('deliver_drop')


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def d_mix(d0, d1, u):
    return unit(np.asarray(d0) * (1 - u) + np.asarray(d1) * u)


def line_points(q_from, p_from, p_to, d0, roll, speed, d1=None, step_t=0.1):
    """직선 경로 (min-jerk). d1 을 주면 공구 방향을 d0 → d1 로 서서히 바꿈. 반환 [(q, dt)]"""
    d1 = d0 if d1 is None else d1
    dist = float(np.linalg.norm(p_to - p_from))
    T = max(0.4, 1.875 * dist / speed)
    n = max(3, int(round(T / step_t)))
    pts, q = [], np.asarray(q_from, float)
    for i in range(1, n + 1):
        u = minjerk(i / n)
        p = p_from + (p_to - p_from) * u
        q, e, ang = ik(p, d_mix(d0, d1, u), q, roll)
        if e > 1e-3 or ang > 2.0:
            raise RuntimeError(f'직선 경로 IK 실패 (오차 {e * 1000:.1f} mm, {ang:.1f}°)')
        pts.append((q, T / n))
    return pts


def polar(p):
    return math.hypot(p[0] - J1_AXIS[0], p[1] - J1_AXIS[1]), math.atan2(p[1] - J1_AXIS[1], p[0] - J1_AXIS[0])


def xyz(r, th, z):
    return np.array([J1_AXIS[0] + r * math.cos(th), J1_AXIS[1] + r * math.sin(th), z])


def route_points(q_from, a, b, r_in, roll0, roll1, lin_speed, ang_speed, d_end=None, z_arc=None, step_t=0.1):
    """빈 공간(1축 가까이, 반지름 r_in)으로 돌아가는 경로: a → (a 각도, r_in) → 원호 → (b 각도, r_in) → b
    원호 높이는 a, b 중 낮은 쪽 (1축 가까이에선 높이 올라가기 어려움). 공구는 수직 아래,
    마지막 구간에서 d_end 로 서서히 바꿈. 손목 회전은 원호 동안 roll0 → roll1. 반환 [(q, dt)], 검사용 점 목록"""
    d_end = DOWN if d_end is None else d_end
    ra, tha = polar(a)
    rb, thb = polar(b)
    z_arc = min(a[2], b[2]) if z_arc is None else z_arc     # 원호는 이동 높이로 (낮은 칸에서 올라오며 안쪽으로)
    a_in, b_in = xyz(r_in, tha, z_arc), xyz(r_in, thb, z_arc)
    out, cart, q = [], [], np.asarray(q_from, float)

    def seg(p0, p1, rl0, rl1, T, f, d0=DOWN, d1=DOWN):
        nonlocal q
        n = max(3, int(round(T / step_t)))
        for i in range(1, n + 1):
            u = minjerk(i / n)
            p = f(u)
            q, e, ang = ik(p, d_mix(d0, d1, u), q, rl0 + (rl1 - rl0) * u)
            if e > 1e-3 or ang > 2.0:
                raise RuntimeError(f'돌아가는 경로 IK 실패 (r {polar(p)[0] * 1000:.0f}, z {p[2] * 1000:.0f} mm)')
            out.append((q, T / n)); cart.append(p)

    def tlin(p0, p1):
        return max(0.4, 1.875 * float(np.linalg.norm(p1 - p0)) / lin_speed)

    if np.linalg.norm(a - a_in) > 0.003:
        seg(a, a_in, roll0, roll0, tlin(a, a_in), lambda u: a + (a_in - a) * u)
    dth = (thb - tha + math.pi) % (2 * math.pi) - math.pi
    Ta = max(0.6, 1.875 * abs(dth) / ang_speed)
    seg(a_in, b_in, roll0, roll1, Ta, lambda u: xyz(r_in, tha + dth * u, z_arc))
    if np.linalg.norm(b - b_in) > 0.003:
        seg(b_in, b, roll1, roll1, tlin(b_in, b), lambda u: b_in + (b - b_in) * u, d1=d_end)
    return out, cart


def solve_up(p, z_target, minimum, d_end=DOWN, step=0.01):
    """쥔 자세에서 수직으로 올라간 점 (가능한 한 z_target, 안 되면 1 cm 씩 낮춤).
    올라가면서 공구를 수직 아래로 세움. 반환 (위치, 모델 q)"""
    z = max(z_target, p.G[2] + minimum)
    while z >= p.G[2] + minimum - 1e-9:
        up = np.array([p.G[0], p.G[1], z])
        try:
            pts = line_points(p.q, p.G, up, p.gd, p.roll, 0.05, d1=d_end)
            return up, pts[-1][0]
        except RuntimeError:
            z -= step
    raise RuntimeError(f'{p.name}: 위로 {minimum * 1000:.0f} mm 도 못 올라감')


# ---------------------------------------------------------------- 트레이 영역 (관절 이동 중 충돌 검사)
class Zone:
    """칸마다 원기둥 (반경 r_buf) 의 높이 top 아래. 빈 칸은 판 높이(top_empty) 까지만"""
    def __init__(self, name, pts, top_full, top_empty, r_buf):
        self.name, self.pts, self.r_buf = name, [np.asarray(p[:2]) for p in pts], r_buf
        self.top_full, self.top_empty = top_full, top_empty
        self.occ = [True] * len(pts)

    def hit(self, p, skip=()):
        xy = np.asarray(p[:2])
        for k, c in enumerate(self.pts):
            if k in skip:
                continue
            top = self.top_full if self.occ[k] else self.top_empty
            if p[2] < top and np.linalg.norm(xy - c) < self.r_buf:
                return True
        return False


def hit_any(p, zones, skip):
    for z in zones:
        if z.hit(p, skip.get(z.name, ())):
            return z.name
    return None


def check_pts(q, below):
    """손가락 끝 + (들고 있으면) 들고 있는 물체 바닥"""
    tip, _ = fk(q)
    out = [tip]
    if below > 0:
        out.append(tip - np.array([0, 0, below]))
    return out


def joint_path_ok(q0, q1, below, zones, skip={}):
    for u in np.linspace(0, 1, 41):
        q = q0 + (q1 - q0) * u
        for p in check_pts(q, below):
            zn = hit_any(p, zones, skip)
            if zn:
                return False, zn, p
    return True, None, None


def cart_path_ok(cart, below, zones, skip={}):
    for c in cart:
        for p in ([c, c - np.array([0, 0, below])] if below > 0 else [c]):
            zn = hit_any(p, zones, skip)
            if zn:
                return False, zn, p
    return True, None, None


# ---------------------------------------------------------------- 계획
def plan(args, verbose=True):
    plugs, m, prods = load_teach(args.teach)
    say = print if verbose else (lambda *a, **k: None)
    zp = Zone('플러그 트레이', [p.G for p in plugs], max(p.G[2] for p in plugs) + args.plug_top,
              min(p.G[2] for p in plugs) - args.plug_below, args.zone_r)
    zd = Zone('완성품 트레이', [p.G for p in prods], max(p.G[2] for p in prods) + args.product_top,
              min(p.G[2] for p in prods) - args.product_below, args.zone_r)
    zones = [zp, zd]
    if getattr(args, 'plug_dz', 0.0):                        # 플러그 쥐는 높이 보정 (트레이 영역은 티칭 높이 기준 그대로)
        for p in plugs:
            p.G = p.G + np.array([0.0, 0.0, args.plug_dz / 1000.0])
        say(f'플러그 쥐는 높이 {args.plug_dz:+.1f} mm 보정')
    if not args.teach_tilt:
        # 티칭 때 물체(플러그·완성품)는 구멍에 수직으로 서 있었고 쥔 점은 물체 축 위 → 같은 점을 수직 공구로 쥐면 됨.
        # 기울어진 채로 놓으면 쥔 점 아래 76 mm 인 완성품 바닥이 옆으로 밀려(15° 면 약 20 mm) 비스듬히 꽂힘
        for p in plugs + prods:
            q, e, ang = ik(p.G, DOWN, p.q, p.roll)
            if e < 1e-3 and ang < 2.0:
                p.gd = DOWN
            else:
                say(f'  (참고) {p.name}: 수직으로 못 쥠 → 티칭 기울기 {p.tilt():.0f}° 그대로')
    P = {'plugs': plugs, 'm': m, 'prods': prods, 'zones': zones}
    bad = 0
    issues = set()                                   # 문제 있는 항목 (plugN / productN / general)
    say(f'트레이 윗면: 플러그 {zp.top_full * 1000:.0f} mm, 완성품 {zd.top_full * 1000:.0f} mm / '
        f'이동 높이 {args.transit_z * 1000:.0f} mm, 돌아가는 원 r {args.r_in * 1000:.0f} mm')
    P['plug_up'], P['prod_up'] = [], []
    for lst, key in ((plugs, 'plug_up'), (prods, 'prod_up')):
        for p in lst:
            try:
                up, q = solve_up(p, args.transit_z, args.min_up)
                P[key].append((up, q))
                say(f'  {p.name:15s} r {polar(p.G)[0] * 1000:5.1f}  z {p.G[2] * 1000:5.1f} → 위 {up[2] * 1000:5.1f} mm  '
                    f'티칭 기울기 {p.tilt():4.1f}° → ' + ('수직으로 쥠' if p.gd is DOWN else '티칭 기울기로 쥠'))
            except RuntimeError as e:
                P[key].append(None); bad += 1; issues.add(p.name.split('_')[0]); say(f'  !! {e}')
    try:
        mq = line_points(m.q, m.G, m.G + np.array([0, 0, args.insert_dz]), m.d, m.roll, 0.05)[-1][0]
        P['m_above'] = (m.G + np.array([0, 0, args.insert_dz]), mq)
        # 완성품 들기: 왼팔이 놓고 빠진 뒤라 조금만 들면 됨. 이동 높이(수직)까지, 최소 10 mm
        P['m_lift'] = solve_up(m, args.transit_z, 0.01, d_end=DOWN, step=0.002)
        say(f'  M_insert        r {polar(m.G)[0] * 1000:5.1f}  z {m.G[2] * 1000:5.1f}, 기울기 {m.tilt():4.1f}° → 꽂기 시작 '
            f'{P["m_above"][0][2] * 1000:5.1f}, 완성품 들고 {P["m_lift"][0][2] * 1000:5.1f} mm')
        if m.tilt() > 8:
            say(f'  (주의) M_insert 가 수직에서 {m.tilt():.0f}° 기울어져 있음 → 꽂기가 비스듬함')
    except RuntimeError as e:
        bad += 1; issues.add('general'); say(f'  !! M: {e}')
        return P, bad
    P['home'] = to_model(args.home)
    # 준비 자세 ready_R: 모든 플러그 칸 경로가 만나는 안쪽 원(r_in, 이동 높이) 위, M 각도에서 왼팔 반대쪽으로 ready_dth
    rM, thM = polar(m.G)
    pr_ = xyz(args.r_in, thM + math.radians(args.ready_dth), args.transit_z)
    qr_, e, ang = ik(pr_, DOWN, m.q, m.roll)
    if e > 1e-3 or ang > 2.0:
        bad += 1; issues.add('general'); say(f'  !! 준비 자세 ready_R IK 실패 {np.round(pr_ * 1000)} mm')
    else:
        P['ready'] = (pr_, qr_)
        say(f'  준비 자세 ready_R: 손끝 {np.round(pr_ * 1000, 1)} mm (M 각도 {math.degrees(thM):.0f}° {args.ready_dth:+.0f}°), '
            f'관절(로봇 값) {np.round(to_raw(qr_), 4).tolist()} rad')
    if not verbose:
        return P, bad
    # 이동 구간 검사: 플러그는 1→5 순서로 꺼내고(꺼낼 칸 뒤 번호만 차 있음), 완성품은 5→1 순서로 채움(놓을 칸 뒤 번호만 차 있음)
    for i, pu in enumerate(P['plug_up']):
        if pu is None:
            continue
        zp.occ = [k >= i for k in range(5)]
        zd.occ = [False] * 5
        ok, zn, pt = joint_path_ok(P['home'], pu[1], 0, zones, {zp.name: (i,)})
        if not ok:
            bad += 1; issues.add(f'plug{i + 1}'); print(f'  !! 홈 → plug{i + 1} 위: {zn} 지남 {np.round(pt * 1000)} mm')
        zp.occ[i] = False
        try:
            _, cart = route_points(pu[1], pu[0], P['m_above'][0], args.r_in, plugs[i].roll, m.roll, 0.06, 0.8, d_end=m.d, z_arc=args.transit_z)
            ok, zn, pt = cart_path_ok(cart, args.plug_below, zones)
            if not ok:
                bad += 1; issues.add(f'plug{i + 1}'); print(f'  !! plug{i + 1} 위 → M 위 (플러그 들고): {zn} 지남 {np.round(pt * 1000)} mm')
        except RuntimeError as e:
            bad += 1; issues.add(f'plug{i + 1}'); print(f'  !! plug{i + 1} 위 → M 위: {e}')
    for k, pu in enumerate(P['prod_up']):
        if pu is None:
            continue
        zp.occ = [True] * 5                       # 최악: 플러그 트레이 꽉 참
        zd.occ = [j > k for j in range(5)]           # 완성품은 5→1 순서로 채움: 놓을 칸보다 뒤 번호만 차 있음
        try:
            _, cart = route_points(P['m_lift'][1], P['m_lift'][0], pu[0], args.r_in, m.roll, prods[k].roll, 0.06, 0.8, z_arc=args.transit_z)
            ok, zn, pt = cart_path_ok(cart, args.product_below, zones, {zd.name: (k,)})
            if not ok:
                bad += 1; issues.add(f'product{k + 1}'); print(f'  !! M 위 → product{k + 1} 위 (완성품 들고): {zn} 지남 {np.round(pt * 1000)} mm')
        except RuntimeError as e:
            bad += 1; issues.add(f'product{k + 1}'); print(f'  !! M 위 → product{k + 1} 위: {e}')
        zd.occ[k] = True
        ok, zn, pt = joint_path_ok(pu[1], P['home'], 0, zones)
        if not ok:
            bad += 1; issues.add(f'product{k + 1}'); print(f'  !! product{k + 1} 위 → 홈: {zn} 지남 {np.round(pt * 1000)} mm')
    print('경로 검사 ' + ('OK' if bad == 0 else f'문제 {bad}건'))
    P['issues'] = issues
    return P, bad


def straight_points(q_from, p_from, p_to, d0, d1, roll0, roll1, speed, step_t=0.1):
    """직선 경로 (min-jerk). 공구 방향 d0 → d1, 손목 회전 roll0 → roll1 을 같이 바꿈. 반환 [(q, dt)], 검사용 점 목록"""
    dist = float(np.linalg.norm(p_to - p_from))
    T = max(0.6, 1.875 * dist / speed)
    n = max(3, int(round(T / step_t)))
    pts, cart, q = [], [], np.asarray(q_from, float)
    for i in range(1, n + 1):
        u = minjerk(i / n)
        p = p_from + (p_to - p_from) * u
        q, e, ang = ik(p, d_mix(d0, d1, u), q, roll0 + (roll1 - roll0) * u)
        if e > 1e-3 or ang > 2.0:
            raise RuntimeError(f'직선 경로 IK 실패 (r {polar(p)[0] * 1000:.0f}, z {p[2] * 1000:.0f} mm, '
                               f'오차 {e * 1000:.1f} mm, {ang:.1f}°)')
        pts.append((q, T / n)); cart.append(p)
    return pts, cart


def plan_deliver(args, P):
    """배달 시험 경로 검사: 완성품 칸 위 → 수직으로 쥐고 들기 → (완성품 들고) 드롭 자세까지 직선 → 놓기 → 다음 칸 위까지 직선.
    완성품은 args.products 순서로 꺼냄. 아직 안 꺼낸 칸은 차 있다고 보고, 플러그 트레이도 꽉 찼다고 봄"""
    grips, drop = load_deliver(args.teach)
    zp, zd = P['zones']
    bad, issues = 0, set()
    for p in grips + [drop]:
        if not args.teach_tilt:
            q, e, ang = ik(p.G, DOWN, p.q, p.roll)
            if e < 1e-3 and ang < 2.0:
                p.gd = DOWN
            else:
                print(f'  (참고) {p.name}: 수직으로 못 쥠 → 티칭 기울기 {p.tilt():.0f}° 그대로')
    D = {'grips': grips, 'drop': drop, 'grip_up': []}
    print(f'배달 시험: 완성품 {args.products} 순서, 완성품 들고 바닥까지 {args.product_below * 1000:.0f} mm')
    for k, p in enumerate(grips):
        try:
            up, q = solve_up(p, args.transit_z, args.min_up)
            D['grip_up'].append((up, q))
            print(f'  {p.name:15s} r {polar(p.G)[0] * 1000:5.1f}  z {p.G[2] * 1000:5.1f} → 위 {up[2] * 1000:5.1f} mm  '
                  f'티칭 기울기 {p.tilt():4.1f}°')
        except RuntimeError as e:
            D['grip_up'].append(None); bad += 1; issues.add(f'grip{k + 1}'); print(f'  !! {e}')
    print(f'  deliver_drop    r {polar(drop.G)[0] * 1000:5.1f}  z {drop.G[2] * 1000:5.1f}  티칭 기울기 {drop.tilt():4.1f}° '
          f'(칸 위에서 직선으로 감)')
    zp.occ = [True] * 5
    zd.occ = [True] * 5
    q_prev = None                                            # None: 홈에서 출발
    for n in args.products:
        k = n - 1
        gu = D['grip_up'][k]
        if gu is None:
            continue
        try:
            if q_prev is None:                               # 홈 → 칸 위 (빈손, 관절 이동)
                ok, zn, pt = joint_path_ok(P['home'], gu[1], 0, [zp, zd], {zd.name: (k,)})
            else:                                            # 드롭 → 칸 위 (빈손, 직선)
                _, cart = straight_points(q_prev, drop.G, gu[0], drop.gd, DOWN, drop.roll, grips[k].roll, args.deliver_speed)
                ok, zn, pt = cart_path_ok(cart, 0, [zp, zd], {zd.name: (k,)})
            if not ok:
                bad += 1; issues.add(f'grip{n}'); print(f'  !! → {grips[k].name} 위 (빈손): {zn} 지남 {np.round(pt * 1000)} mm')
            zd.occ[k] = False                                # 꺼냄
            pts, cart = straight_points(gu[1], gu[0], drop.G, DOWN, drop.gd, grips[k].roll, drop.roll, args.deliver_speed)
            ok, zn, pt = cart_path_ok(cart, args.product_below, [zp, zd])
            if not ok:
                bad += 1; issues.add(f'grip{n}'); print(f'  !! {grips[k].name} 위 → 드롭 (완성품 들고): {zn} 지남 {np.round(pt * 1000)} mm')
            q_prev = pts[-1][0]
        except RuntimeError as e:
            bad += 1; issues.add(f'grip{n}'); print(f'  !! {grips[k].name}: {e}')
            q_prev = drop.q
    if q_prev is not None:
        ok, zn, pt = joint_path_ok(q_prev, P['home'], 0, [zp, zd])
        if not ok:
            bad += 1; issues.add('drop'); print(f'  !! 드롭 → 홈: {zn} 지남 {np.round(pt * 1000)} mm')
    print('배달 경로 검사 ' + ('OK' if bad == 0 else f'문제 {bad}건'))
    P['deliver'] = D
    P.setdefault('issues', set()).update(issues)
    return bad


# ---------------------------------------------------------------- 실행
def run(args, P):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    zones = P['zones']

    class Exec(Node):
        def __init__(self):
            super().__init__('omx_right_pickplace')
            self.js = None
            self.create_subscription(JointState, args.js_topic,
                                     lambda msg: setattr(self, 'js', dict(zip(msg.name, msg.position))), 10)
            self.ac = ActionClient(self, FollowJointTrajectory, args.action)
            self.grip_cmd = None
            self.arm_cmd = None              # 마지막 명령 (모델 값)
            self.bias = np.zeros(5)
            self.bias_applied = np.zeros(5)

        def q_now(self):
            t0 = time.time()
            while self.js is None or not all(j in self.js for j in ARM + [GRIP]):
                rclpy.spin_once(self, timeout_sec=0.1)
                if time.time() - t0 > 3.0:
                    print(f'  ... {args.js_topic} 를 못 받는 중 (오른팔 팔로워, ROS_DOMAIN_ID 확인)')
                    t0 = time.time()
            rclpy.spin_once(self, timeout_sec=0.02)
            return to_model([self.js[j] for j in ARM]), self.js[GRIP]

        def send(self, pts, label, settle=False):
            if args.step:
                flush_stdin()
                input(f'\n  [Enter] {label} ')
            q_cur, g_cur = self.q_now()
            if self.grip_cmd is None:
                self.grip_cmd = g_cur
            if self.arm_cmd is None:
                self.arm_cmd = q_cur
            t, last_q, last_g = 0.0, self.arm_cmd, self.grip_cmd
            seq = [(0.0, np.asarray(self.arm_cmd, float), float(self.grip_cmd))]
            for q, g, dt in pts:
                q = last_q if q is None else np.asarray(q, float)
                g = last_g if g is None else float(g)
                t += dt
                seq.append((t, q, g))
                last_q, last_g = q, g
            self.grip_cmd = last_g
            T = t
            b0, b1 = self.bias_applied, (self.bias if args.sag_comp else np.zeros(5))
            cmd = [(tk, qk + b0 + (b1 - b0) * minjerk(tk / T if T > 0 else 1.0), gk) for tk, qk, gk in seq]
            traj = JointTrajectory()
            traj.joint_names = ARM + [GRIP]
            for k in range(1, len(cmd)):
                tk, qk, gk = cmd[k]
                if k == len(cmd) - 1:
                    vq, vg = np.zeros(5), 0.0
                else:
                    tp, qp, gp = cmd[k - 1]
                    tn, qn, gn = cmd[k + 1]
                    vq, vg = (qn - qp) / (tn - tp), (gn - gp) / (tn - tp)
                pt = JointTrajectoryPoint()
                pt.positions = [float(v) for v in to_raw(qk)] + [float(gk)]
                pt.velocities = [float(v) for v in vq] + [float(vg)]
                pt.time_from_start = Duration(sec=int(tk), nanosec=int((tk % 1) * 1e9))
                traj.points.append(pt)
            self.bias_applied = b1
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj
            while not self.ac.wait_for_server(timeout_sec=3.0):
                print(f'  ... 액션 서버 {args.action} 를 못 찾는 중')
            fut = self.ac.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut)
            gh = fut.result()
            if not gh.accepted:
                raise RuntimeError(f'{label}: 궤적 거부됨')
            rf = gh.get_result_async()
            try:
                rclpy.spin_until_future_complete(self, rf)
            except KeyboardInterrupt:
                gh.cancel_goal_async()
                raise
            if rf.result().result.error_code != 0:
                raise RuntimeError(f'{label}: 실행 오류 code={rf.result().result.error_code}')
            self.arm_cmd = last_q
            time.sleep(0.15)
            q_act, g_act = self.q_now()
            err = last_q - q_act
            print(f'  ✓ {label} ({T:.1f}s)  끝 높이오차 {(fk(last_q)[0][2] - fk(q_act)[0][2]) * 1000:+.1f} mm  그리퍼 {g_act:.3f}')
            if args.sag_comp:
                self.bias = np.clip(self.bias + args.sag_gain * err, -0.12, 0.12)
                if settle and np.max(np.abs(err)) > math.radians(0.3):
                    sb, args.step = args.step, False
                    try:
                        self.send([(last_q, None, 0.6)], f'{label} (처짐 보정)')
                    finally:
                        args.step = sb
            return last_q

        def joint_move(self, q_to, label, below):
            q0 = self.arm_cmd if self.arm_cmd is not None else self.q_now()[0]
            ok, zn, pt = joint_path_ok(q0, q_to, below, zones)
            if not ok:
                raise RuntimeError(f'{label}: 관절 경로가 {zn} 을 지남 ({np.round(pt * 1000)} mm). '
                                   '텔레옵으로 팔을 트레이 위쪽으로 옮긴 뒤 다시 실행하세요.')
            T = max(0.6, 1.875 * float(np.max(np.abs(q_to - q0))) / args.fast_vel)
            n = max(3, int(round(T / 0.1)))
            return self.send([(q0 + (q_to - q0) * minjerk(i / n), None, T / n) for i in range(1, n + 1)], label)

        def line(self, p, a, b, speed, label, settle=False, d0=None, d1=None):
            """직선. d0→d1 공구 방향 (기본: 티칭 방향 그대로)"""
            q0 = self.arm_cmd if self.arm_cmd is not None else self.q_now()[0]
            pts = line_points(q0, a, b, p.gd if d0 is None else d0, p.roll, speed, d1=d1)
            return self.send([(q, None, dt) for q, dt in pts], label, settle=settle)

        def route(self, a, b, roll1, label, below, d_end=None):
            """칸 위 → (1축 가까운 원으로 돌아서) → 다른 칸 위. 공구 수직 아래 (마지막에 d_end 로)"""
            q0 = self.arm_cmd
            pts, cart = route_points(q0, a, b, args.r_in, float(q0[4]), roll1, args.mid_speed, args.arc_vel, d_end=d_end,
                                     z_arc=args.transit_z)
            ok, zn, pt = cart_path_ok(cart, below, zones)
            if not ok:
                raise RuntimeError(f'{label}: {zn} 위를 지남 ({np.round(pt * 1000)} mm)')
            return self.send([(q, None, dt) for q, dt in pts], label)

        def gripper(self, g, label, dt=0.8):
            return self.send([(None, g, dt)], label)

    rclpy.init()
    node = Exec()
    print('연결 확인 중...')
    q0, g0 = node.q_now()
    print(f'  /joint_states OK  현재 그리퍼 {g0:.3f}')
    while not node.ac.wait_for_server(timeout_sec=3.0):
        print(f'  ... 액션 서버 {args.action} 를 못 찾는 중')
    print('  액션 서버 OK')

    plugs, m, prods = P['plugs'], P['m'], P['prods']
    g_open = args.g_open if args.g_open is not None else max(p.grip for p in plugs) + 0.28
    print(f'  그리퍼 열기 {g_open:.2f} (바꾸려면 --g-open)')
    g_miss = min(p.grip for p in plugs) - args.miss_margin

    def pick_plug(i):
        p, (up, q_up) = plugs[i], P['plug_up'][i]
        node.joint_move(q_up, f'{p.name} 위로', 0)
        node.gripper(g_open, '그리퍼 열기')
        node.line(p, up, p.G, args.slow_speed, f'{p.name} 내려가기', settle=True, d0=DOWN, d1=p.gd)
        node.gripper(args.g_close, '쥐기', dt=1.0)
        _, g = node.q_now()
        if g < g_miss:
            node.gripper(g_open, '열기')
            node.line(p, p.G, up, args.slow_speed, '위로', d1=DOWN)
            raise RuntimeError(f'{p.name}: 못 잡음 (그리퍼 {g:.3f} < {g_miss:.3f}). 칸이 비었거나 위치가 어긋남')
        node.line(p, p.G, up, args.slow_speed, f'{p.name} 들어올리기', d1=DOWN)

    def place_back(i):
        p, (up, _) = plugs[i], P['plug_up'][i]
        node.line(p, up, p.G + np.array([0, 0, args.release]), args.slow_speed, f'{p.name} 내려놓기', settle=True,
                  d0=DOWN, d1=p.gd)
        node.gripper(g_open, '놓기')
        node.line(p, p.G + np.array([0, 0, args.release]), up, args.slow_speed, '위로 빠지기', d1=DOWN)

    zones[0].occ = [True] * 5                     # 플러그 트레이: 다 차 있다고 보고 검사
    try:
        node.joint_move(P['home'], '홈으로', 0)
        if args.mode == 'lift':
            for n in args.plugs:
                print(f'\n=== {plugs[n - 1].name}: 집었다 같은 칸에 내려놓기 ===')
                pick_plug(n - 1)
                time.sleep(args.hold)
                place_back(n - 1)
            node.joint_move(P['home'], '홈으로', 0)
        elif args.mode == 'deliver':
            D = P['deliver']
            drop = D['drop']
            g_miss_p = min(g.grip for g in D['grips']) - args.miss_margin
            zones[1].occ = [True] * 5                 # 완성품 트레이: 아직 안 꺼낸 칸은 차 있음
            at_drop = False                            # False: 홈에서 출발
            for n in args.products:
                k = n - 1
                gp, (up, q_up) = D['grips'][k], D['grip_up'][k]
                print(f'\n=== {gp.name} → 드롭 ===')
                if not at_drop:
                    node.joint_move(q_up, f'{gp.name} 위로', 0)
                else:
                    pts, _ = straight_points(node.arm_cmd, drop.G, up, drop.gd, DOWN, float(node.arm_cmd[4]), gp.roll,
                                             args.deliver_speed)
                    node.send([(q, None, dt) for q, dt in pts], f'{gp.name} 위로 (직선)')
                node.gripper(g_open, '그리퍼 열기')
                zones[1].occ[k] = False
                node.line(gp, up, gp.G, args.slow_speed, f'{gp.name} 내려가기', settle=True, d0=DOWN, d1=gp.gd)
                node.gripper(args.g_close, '쥐기', dt=1.0)
                _, g = node.q_now()
                if g < g_miss_p:
                    node.gripper(g_open, '열기')
                    node.line(gp, gp.G, up, args.slow_speed, '위로', d1=DOWN)
                    raise RuntimeError(f'{gp.name}: 못 잡음 (그리퍼 {g:.3f} < {g_miss_p:.3f}). 칸이 비었거나 위치가 어긋남')
                node.line(gp, gp.G, up, args.slow_speed, f'{gp.name} 들어올리기 (수직)', d1=DOWN)
                pts, _ = straight_points(node.arm_cmd, up, drop.G, DOWN, drop.gd, float(node.arm_cmd[4]), drop.roll,
                                         args.deliver_speed)
                node.send([(q, None, dt) for q, dt in pts], '드롭 자세로 (완성품 들고, 직선)', settle=True)
                node.gripper(g_open, '떨어뜨리기')
                time.sleep(args.hold)
                at_drop = True
            node.joint_move(P['home'], '홈으로', 0)
        else:
            i, k = args.plug - 1, args.product - 1
            print(f'\n=== {plugs[i].name} → M 꽂기 → product{k + 1} ===')
            pick_plug(i)
            zones[0].occ[i] = False
            above, q_above = P['m_above']
            start = P['plug_up'][i][0]
            if args.ready_wait:
                pr_, _ = P['ready']
                node.route(start, pr_, m.roll, '준비 자세 ready_R 로 (플러그 들고)', args.plug_below)
                flush_stdin()
                input(f'\n  [준비 자세 ready_R] 손끝 {np.round(pr_ * 1000)} mm 에서 대기. Enter 를 누르면 M 위로 ')
                start = pr_
            node.route(start, above, m.roll, 'M 위로 (플러그 들고)', args.plug_below, d_end=m.d)
            flush_stdin()
            input('\n  왼팔이 소켓을 들고 M 에 있으면 Enter (꽂기 시작) ')
            target = m.G - np.array([0, 0, args.insert_extra])       # 티칭보다 조금 더 눌러서 끝까지
            node.line(m, above, target, args.insert_speed, 'M 에 꽂기', settle=True)
            q_act, _ = node.q_now()
            depth_err = (fk(q_act)[0][2] - m.G[2]) * 1000             # 티칭 M_insert 기준 (+ 면 덜 들어감)
            print(f'  꽂은 깊이: 티칭보다 {depth_err:+.1f} mm' + (' → OK' if depth_err <= args.insert_tol * 1000 else ''))
            if depth_err > args.insert_tol * 1000:
                node.line(m, target, above, args.slow_speed, '실패: M 위로 빠지기')
                raise RuntimeError(f'꽂기 실패: 목표 깊이까지 못 들어감 ({depth_err:+.1f} mm). 플러그는 쥔 상태')
            while True:
                flush_stdin()
                s = input('\n  결합 확인됨. 왼팔에서 r+Enter 로 소켓을 놓고 빠지게 한 뒤, 여기서 r+Enter > ')
                if s.strip().lower() == 'r':
                    break
            lift, q_lift = P['m_lift']
            node.line(m, target, lift, args.slow_speed, '완성품 들어올리기', d1=DOWN)
            pd, (pup, q_pup) = prods[k], P['prod_up'][k]
            zones[1].occ = [j > k for j in range(5)]    # 완성품은 5→1 순서로 채움 (앞 번호 칸 위로 돌아서 지나감)
            node.route(lift, pup, pd.roll, f'{pd.name} 위로 (완성품 들고)', args.product_below)
            node.line(pd, pup, pd.G + np.array([0, 0, args.release]), args.slow_speed, f'{pd.name} 에 꽂기', settle=True,
                      d0=DOWN, d1=pd.gd)
            node.gripper(g_open, '놓기')
            node.line(pd, pd.G + np.array([0, 0, args.release]), pup, args.slow_speed, '위로 빠지기', d1=DOWN)
            node.joint_move(P['home'], '홈으로', 0)
        print('\n완료')
    except KeyboardInterrupt:
        print('\n중단')
    except RuntimeError as e:
        print(f'\n정지: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def build_parser():
    ap = argparse.ArgumentParser()
    ap.add_argument('--teach', default='teach_right.yaml')
    ap.add_argument('--mode', choices=['lift', 'cell', 'deliver'], default='lift')
    ap.add_argument('--products', type=int, nargs='*', default=[1, 2, 3, 4, 5],
                    help='deliver: 꺼낼 완성품 칸 순서 (product*_grip → deliver_drop)')
    ap.add_argument('--deliver-speed', type=float, default=0.25,
                    help='deliver: 칸 위 ↔ 드롭 직선 최고 속도 (m/s, 배율 안 곱함, arm_node deliver_speed 와 같게)')
    ap.add_argument('--plan-only', action='store_true')
    ap.add_argument('--step', action='store_true', help='동작마다 Enter')
    ap.add_argument('--plugs', type=int, nargs='*', default=[1, 2, 3, 4, 5], help='lift: 집어볼 플러그 칸')
    ap.add_argument('--plug-dz', type=float, default=0.0, help='플러그 쥐는 높이 보정 (mm, + 위로). 예: -5')
    ap.add_argument('--plug', type=int, default=1, help='cell: 집을 플러그 칸')
    ap.add_argument('--product', type=int, default=5, help='cell: 완성품을 꽂을 칸 (5→1 순서로 채움: 앞 번호 칸 위를 지나가기 때문)')
    ap.add_argument('--hold', type=float, default=0.5)
    ap.add_argument('--ready-wait', action='store_true', help='cell: 준비 자세 ready_R 에서 멈추고 Enter 기다림')
    ap.add_argument('--ready-dth', type=float, default=-35.0,
                    help='ready_R 각도: M 방향에서 이만큼 (deg, - 가 왼팔 반대쪽). -35° 면 왼팔 ready_L 과 중심선 거리 약 100 mm')
    ap.add_argument('--home', type=float, nargs=5, default=[0.0, -1.55, 1.45, 1.45, 0.0],
                    help='홈 (로봇 원래 값 rad). 기본: 몸 쪽으로 접은 자세')
    ap.add_argument('--j4-offset', type=float, default=0.0, help='오른팔 joint4 0점 보정 (rad, 모델 = 로봇 + 이 값). 새 오른팔 0, 예전 기체 3.1416')
    # 기하
    ap.add_argument('--plug-below', type=float, default=0.015, help='쥔 점 아래로 플러그가 나온 길이 (m)')
    ap.add_argument('--product-below', type=float, default=None,
                    help='쥔 점 아래로 완성품 바닥까지 (m). 기본: M_insert 높이 - 왼팔 M 소켓 바닥(67.5 mm)')
    ap.add_argument('--left-socket-bottom', type=float, default=0.0675)
    ap.add_argument('--plug-top', type=float, default=0.012, help='플러그 칸: 쥔 점 위로 플러그 윗면까지')
    ap.add_argument('--product-top', type=float, default=0.012, help='완성품 칸: 쥔 점 위로 윗면까지')
    ap.add_argument('--zone-r', type=float, default=0.025, help='트레이 영역 반경 (칸 중심선에서)')
    ap.add_argument('--transit-z', type=float, default=0.155, help='칸 사이 이동 높이 (손끝, m). 못 가면 칸마다 낮춤')
    ap.add_argument('--r-in', type=float, default=0.12, help='칸 사이 이동 때 돌아가는 원 반지름 (1축에서, m)')
    ap.add_argument('--min-up', type=float, default=0.03, help='쥔 자세에서 최소로 올라가는 높이')
    ap.add_argument('--insert-dz', type=float, default=0.02, help='M 에서 꽂기 시작 높이 (M_insert 위)')
    ap.add_argument('--insert-tol', type=float, default=0.003, help='티칭 깊이보다 이만큼 덜 들어가도 OK (m)')
    ap.add_argument('--insert-extra', type=float, default=0.004, help='티칭 M_insert 보다 더 내려 누르는 양 (m)')
    ap.add_argument('--teach-tilt', action='store_true', help='집기·놓기를 티칭 기울기 그대로 (기본: 수직)')
    ap.add_argument('--release', type=float, default=0.002, help='놓을 때 바닥에서 띄우는 높이')
    # 속도·그리퍼
    ap.add_argument('--slow-speed', type=float, default=0.03)
    ap.add_argument('--insert-speed', type=float, default=0.01, help='꽂는 속도 (m/s)')
    ap.add_argument('--fast-vel', type=float, default=0.8, help='관절 이동 최고 속도 (rad/s)')
    ap.add_argument('--mid-speed', type=float, default=0.06, help='돌아가는 경로 직선 속도 (m/s)')
    ap.add_argument('--arc-vel', type=float, default=0.8, help='돌아가는 경로 원호 각속도 (rad/s)')
    ap.add_argument('--g-open', type=float, default=None, help='열기 (기본: 티칭 쥔 값 최대 + 0.28)')
    ap.add_argument('--g-close', type=float, default=0.0, help='닫기 목표 (전류 제한이라 플러그에서 멈춤)')
    ap.add_argument('--miss-margin', type=float, default=0.05, help='티칭 쥔 값보다 이만큼 더 닫히면 못 잡은 것')
    ap.add_argument('--no-sag-comp', dest='sag_comp', action='store_false')
    ap.add_argument('--sag-gain', type=float, default=0.8)
    ap.add_argument('--action', default='/arm_controller/follow_joint_trajectory')
    ap.add_argument('--js-topic', default='/joint_states')
    ap.add_argument('--ik-speed', type=float, default=1.5, help='단독 실행: 닿는 구간(slow/insert) 속도 배율 (omx_cell_infer 와 같음)')
    ap.add_argument('--ik-fast', type=float, default=2.2, help='단독 실행: 공중 이동(mid/fast/arc) 속도 배율 (omx_cell_infer 와 같음)')
    ap.add_argument('--domain', type=int, default=97, help='단독 실행: 이 ROS_DOMAIN_ID 가 아니면 안 움직임 (오른팔 팔로워 97)')
    ap.add_argument('--no-domain-check', action='store_true')
    return ap


def finish_args(args):
    OFF[3] = args.j4_offset
    if args.product_below is None:
        _, m, _ = load_teach(args.teach)
        args.product_below = float(m.G[2] - args.left_socket_bottom)
    return args


def main():
    args = build_parser().parse_args()
    finish_args(args)
    # 단독 실행 기본값 (parser 기본값은 omx_bi_record/omx_cell_infer 가 같이 쓰므로 여기서만 바꿈)
    if '--plug-dz' not in sys.argv:
        args.plug_dz = -3.0                                  # 새 오른팔 티칭 기준 -3 mm (omx_cell_infer 기본과 같음)
    for k in ('slow_speed', 'mid_speed', 'arc_vel', 'fast_vel'):
        setattr(args, k, getattr(args, k) * (args.ik_speed if k == 'slow_speed' else args.ik_fast))
    print(f'속도: slow {args.slow_speed:.3f} m/s  mid {args.mid_speed:.3f} m/s  fast {args.fast_vel:.2f} rad/s  '
          f'arc {args.arc_vel:.2f} rad/s  (배율 x{args.ik_speed}/x{args.ik_fast}),  플러그 높이 {args.plug_dz:+.1f} mm')
    dom = os.environ.get('ROS_DOMAIN_ID', '0')
    if not args.plan_only and not args.no_domain_check and dom != str(args.domain):
        sys.exit(f'정지: ROS_DOMAIN_ID={dom} (오른팔은 {args.domain}). export ROS_DOMAIN_ID={args.domain} 후 다시 실행')
    print(f'완성품: 쥔 점 아래로 {args.product_below * 1000:.0f} mm (M_insert 높이 기준)')
    P, bad = plan(args, verbose=(args.mode != 'deliver'))
    if args.mode == 'deliver':
        bad += plan_deliver(args, P)
    if args.plan_only:
        return
    if bad:                                          # 이번 실행에 쓰는 칸에 문제가 있을 때만 멈춤
        if args.mode == 'deliver':
            use = {'general', 'drop'} | {f'grip{n}' for n in args.products}
        elif args.mode == 'cell':
            use = {'general', f'plug{args.plug}', f'product{args.product}'}
        else:
            use = {'general'} | {f'plug{n}' for n in args.plugs}
        hit = sorted(P['issues'] & use)
        if hit:
            print(f'정지: 이번에 쓰는 항목에 경로 문제 {hit}')
            return
        print(f'(참고) 문제는 {sorted(P["issues"])} 에만 있음 → 이번 실행(' +
              (f'plug{args.plug} → product{args.product}' if args.mode == 'cell'
               else f'products {args.products}' if args.mode == 'deliver' else f'plugs {args.plugs}') + ') 은 진행')
    run(args, P)


if __name__ == '__main__':
    main()
