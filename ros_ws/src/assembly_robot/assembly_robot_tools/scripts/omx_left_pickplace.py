#!/usr/bin/env python3
"""OMX 왼팔 단독: 부채꼴 받침대에서 소켓을 옆으로 집어 빈 칸에 내려놓기를 반복 (ROS 2 Jazzy)

전제
  - ROBOTIS 팔로워만 실행 (리더는 끄기! 리더가 켜져 있으면 명령이 섞임)
      ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py port_name:=/dev/omx_left_follower
  - 이 스크립트는 /arm_controller/follow_joint_trajectory 액션으로 팔을 움직이고 /joint_states 를 읽음

경로 원칙 (옆 칸과 안 부딪히게)
  - 빈손 이동: 받침대 안쪽 낮은 원(1축에서 inner_r, 높이 inner_z)을 따라 돈다. 받침대 안쪽은 비어 있음
  - 소켓 들고 이동: 칸 바로 위 안전 높이(z_safe)까지 [수직]으로 올라간 뒤에만 옆으로. 소켓 바닥이 이웃 소켓 윗면(85 mm)보다 위
  - 칸으로 들어가고 나올 때는 반지름 방향 직선 또는 수직 직선으로만, 느리게
  - 관절 보간 이동은 실행 전에 매번 경로를 샘플링해서 받침대 영역 침범 여부를 검사 (침범하면 멈춤)
  (수평 자세로는 높이 7 cm 이상에서 1축 170 mm 안쪽으로 못 들어와서, 안쪽 높은 곳으로 돌아가는 경로는 못 씀)

집기:  접근점(안쪽 160 mm, 쥐는 높이) → [반지름 직선] 쥐는 점 → 닫기·확인 → [수직] 안전 높이
이동:  [관절] 목표 칸 위 안전 높이
놓기:  [수직] 놓는 점(3 mm 위) → 열기 → [반지름 직선] 뒤로 빠지기 → 안쪽 원 → [관절] 다음 칸 안쪽 원 → 접근점

실행 예
  python3 omx_left_pickplace.py --plan-only                 # 로봇 없이 경로·IK만 검사
  python3 omx_left_pickplace.py --step --cycles 1           # 동작마다 Enter 로 한 단계씩
  python3 omx_left_pickplace.py --cycles 10                 # 연속 10회
  python3 omx_left_pickplace.py --teach teach_left.yaml     # 티칭한 slotN_grip 자세를 기준으로
  python3 omx_left_pickplace.py --teach teach_left.yaml --mode hold   # 카메라 없이 M 에서 소켓 들고 대기 (오른팔 티칭용)
"""
import argparse
import math
import os
import sys
import time

import numpy as np

# ---------------------------------------------------------------- 기구학 (omx_f URDF, ROBOTIS jazzy)
CHAIN = [((-0.01125, 0.0, 0.034), 'z'), ((0.0, 0.0, 0.0635), 'y'), ((0.0415, 0.0, 0.11315), 'y'),
         ((0.162, 0.0, 0.0), 'y'), ((0.0287, 0.0, 0.0), 'x')]
TIP = np.array([0.088, -0.0016, 0.0])          # 손가락 끝쪽 쥐는 점 (link5 기준)
J1_AXIS = np.array([-0.01125, 0.0])             # 1축 회전 중심 (base 기준 xy)
LIMITS = np.array([[-2.83, 2.83], [-1.87, 1.66], [-1.57, 1.68], [-1.9, 2.0], [-1.57, 1.57]])
ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
GRIP = 'gripper_joint_1'


def _rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == 'x':
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 'y':
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk(q):
    R, p = np.eye(3), np.zeros(3)
    for (xyz, axis), a in zip(CHAIN, q):
        p = p + R @ np.array(xyz)
        R = R @ _rot(axis, a)
    return p + R @ TIP, R[:, 0]


def ik(pt, d, q0, roll=0.0, iters=200):
    """손가락 끝을 pt 에, 공구 방향을 d 에 맞추는 수치 IK (감쇠 최소제곱). 반환: q, 위치오차(m), 각도오차(deg)"""
    q = np.array(q0, float)
    for _ in range(iters):
        p, x = fk(q)
        r = np.concatenate([p - pt, 0.05 * (x - d), [0.02 * (q[4] - roll)]])
        if np.linalg.norm(r[:3]) < 2e-5 and np.linalg.norm(x - d) < 2e-3:
            break
        J = np.zeros((7, 5))
        for k in range(5):
            dq = np.zeros(5); dq[k] = 1e-5
            p2, x2 = fk(q + dq)
            r2 = np.concatenate([p2 - pt, 0.05 * (x2 - d), [0.02 * (q[4] + dq[4] - roll)]])
            J[:, k] = (r2 - r) / 1e-5
        step = np.linalg.solve(J.T @ J + 1e-6 * np.eye(5), J.T @ r)
        q = np.clip(q - step, LIMITS[:, 0], LIMITS[:, 1])
        if np.linalg.norm(step) < 1e-7:          # 더 못 줄임 (방향은 측면 오프셋 때문에 0.3~0.5° 남음)
            break
    p, x = fk(q)
    ang = math.degrees(math.acos(max(-1.0, min(1.0, float(x @ d)))))
    return q, float(np.linalg.norm(p - pt)), ang


def ik_pos(pt, q0, roll=0.0, iters=300):
    """위치만 맞추는 IK (공구 방향은 자유). 반환 q, 위치오차(m)"""
    q = np.array(q0, float)
    for _ in range(iters):
        p, _ = fk(q)
        r = np.concatenate([p - pt, [0.02 * (q[4] - roll)]])
        if np.linalg.norm(r[:3]) < 2e-5:
            break
        J = np.zeros((4, 5))
        for k in range(5):
            dq = np.zeros(5); dq[k] = 1e-5
            p2, _ = fk(q + dq)
            J[:, k] = (np.concatenate([p2 - pt, [0.02 * (q[4] + dq[4] - roll)]]) - r) / 1e-5
        step = np.linalg.solve(J.T @ J + 1e-4 * np.eye(5), J.T @ r)
        q = np.clip(q - step, LIMITS[:, 0], LIMITS[:, 1])
    return q, float(np.linalg.norm(fk(q)[0] - pt))


def radial(pt):
    v = np.asarray(pt[:2]) - J1_AXIS
    v = v / np.linalg.norm(v)
    return np.array([v[0], v[1], 0.0])


# ---------------------------------------------------------------- 슬롯과 경유점
class Slot:
    def __init__(self, name, grip_pt, seed, roll):
        self.name, self.G, self.seed, self.roll = name, np.asarray(grip_pt, float), np.asarray(seed, float), roll
        self.d = radial(self.G)


def slots_from_layout(args):
    out = []
    seed = np.array([0.5, -0.1, 0.9, -0.8, 0.0])
    for i, a in enumerate(args.angles):
        th = math.radians(a)
        G = np.array([J1_AXIS[0] + args.radius * math.cos(th), args.radius * math.sin(th), args.grip_z])
        s0 = seed.copy(); s0[0] = th
        out.append(Slot(f'slot{i + 1}', G, s0, 0.0))
    return out


def slots_from_teach(path, args):
    import yaml
    with open(path) as f:
        data = yaml.safe_load(f)
    out = []
    for i in range(1, len(args.angles) + 1):
        e = data.get(f'slot{i}_grip')
        if e is None:
            sys.exit(f'{path} 에 slot{i}_grip 이 없음')
        q = np.array([e['joints_rad'][j] for j in ARM])
        G, _ = fk(q)
        out.append(Slot(f'slot{i}', G, q, float(q[4])))
    return out


def m_slot(args):
    """M(공중 결합 지점) 을 Slot 처럼 다룸. 티칭 파일에 M_hold 가 있으면 그 자세, 없으면 --m 좌표"""
    if args.teach:
        import yaml
        with open(args.teach) as f:
            data = yaml.safe_load(f)
        e = data.get('M_hold')
        if e is not None and not args.m_from_args:
            q = np.array([e['joints_rad'][j] for j in ARM])
            P, x = fk(q)
            ms = Slot('M', P, q, float(q[4]))
            ms.d = x / np.linalg.norm(x)          # M 은 공중이라 수평 강제 안 함: 티칭한 공구 방향 그대로
            ms.q = q
            return ms, 'teach M_hold'
    P = np.array(args.m, float)
    th = math.atan2(P[1] - J1_AXIS[1], P[0] - J1_AXIS[0])
    ms = Slot('M', P, [th, -0.1, 0.9, -0.8, 0.0], 0.0)
    ms.q = None
    return ms, '--m 좌표'


def m_points(ms, args):
    """M 경유점: m(필수), m_drop(놓은 뒤 아래로 빠지는 관절 경로), pre(M 직전 경유점 후보들)"""
    wm = {'m': ms.G}
    qm = {}
    seed = ms.q if ms.q is not None else ms.seed
    for k, p in wm.items():
        if k == 'm' and ms.q is not None:
            qm[k] = ms.q
            continue
        q, e, ang = ik(p, ms.d, seed, ms.roll)
        if e < 1e-3 and ang < 2.0:
            qm[k] = q
    if 'm' not in qm:
        raise RuntimeError('M 지점 IK 실패 (M_hold 를 다시 티칭하거나 --m 으로 지정)')
    # 놓은 뒤 빠지기: 오른팔이 위에서 완성품을 잡고 있으니 '아래로만'. 손끝을 수직으로 m_drop 만큼 내림
    # (손가락이 소켓 바닥 아래로: 쥔 점 아래 소켓 22 mm + 손가락 두께 절반 15.5 mm + 여유).
    # M 이 관절 한계 근처라 공구 방향을 고정하면 못 내려가서 방향은 자유(위치만 IK)
    qs, q = [], qm['m']
    for k in range(1, 31):
        q, err = ik_pos(ms.G - np.array([0, 0, args.m_drop * k / 30]), q, ms.roll)
        if err > 1e-3:
            qs = None
            break
        qs.append(q)
    if qs:
        wm['m_drop'], qm['m_drop'] = ms.G - np.array([0, 0, args.m_drop]), qs
    else:
        print(f'  (참고) M 에서 아래로 {args.m_drop * 1000:.0f} mm 못 내려감 → 놓은 뒤 바로 홈으로 (위쪽 충돌 주의)')
    # M 으로 들어가기 전 경유점 후보: M 위(높은 것부터), 조금 뒤로 물린 위치까지. 경유점 → M 직선이 되는 것만
    dh = np.array([ms.d[0], ms.d[1], 0.0])
    dh = dh / (np.linalg.norm(dh) + 1e-9)
    cands = []
    top = max(0.02, args.z_safe - ms.G[2])
    hz = math.hypot(ms.d[0], ms.d[1])
    pitch0 = math.atan2(-ms.d[2], hz)                       # 아래로 숙인 각 (+ 아래)
    for dz in np.arange(top, 0.0149, -0.01):
        for back in (0.0, 0.02, 0.04):
            p = ms.G + np.array([0, 0, dz]) - back * dh
            for dp in (0, 10, -10, 20, -20, 30, 45):          # 경유점에서는 공구 기울기를 조금 바꿔도 됨
                pit = pitch0 + math.radians(dp)
                d2 = np.array([dh[0] * math.cos(pit), dh[1] * math.cos(pit), -math.sin(pit)])
                q, e, ang = ik(p, d2, seed, ms.roll)
                if e > 1e-3 or ang > 2.0:
                    continue
                kind = None
                if dp == 0:
                    try:
                        line_points(q, p, ms.G, ms.d, ms.roll, 0.03)
                        kind = 'line'
                    except RuntimeError:
                        pass
                if kind is None and joint_path_ok(q, qm['m'], True)[0] \
                        and max(abs(q - qm['m'])) < math.radians(45):
                    kind = 'joint'                          # 짧은 관절 이동으로 M 에 들어감
                if kind:
                    cands.append((p, q, kind))
                    break
    qm['pre'] = cands
    return wm, qm


def flush_stdin():
    """이동 중에 눌린 키(Enter 등)가 쌓여 있다가 다음 input() 에 바로 먹히는 걸 막음"""
    try:
        import termios
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    except Exception:
        pass


def ask_release():
    """M 에서 대기. 'r' + Enter 를 쳐야만 놓음 (그냥 Enter, 실수로 눌린 키는 무시)"""
    while True:
        flush_stdin()
        s = input('\n  M 에서 소켓을 들고 대기 중. 놓으려면 r 입력 후 Enter (계속 들고 있으려면 그냥 두기) > ')
        if s.strip().lower() == 'r':
            return
        print('  r 이 아니라서 계속 들고 있음')


def m_route(q_high, p_high, s, qm):
    """칸 위(z_safe) → M 경로. 반환: [('line', p_from, p_to, d, roll) | ('joint', q) ...], M 직전 경유점 p
    1) 칸 위 → 경유점 관절 이동  2) 안 되면 칸 위에서 안쪽으로 직선으로 빠진 뒤 관절 이동  3) 그래도 안 되면 None"""
    if joint_path_ok(q_high, qm['m'], True)[0] and not qm['pre']:
        return [('joint', qm['m'])], None
    starts = [(q_high, [])]
    th = math.atan2(p_high[1] - J1_AXIS[1], p_high[0] - J1_AXIS[0])
    for r_in in (STAND_R0 - 0.015, STAND_R0 - 0.03, STAND_R0 - 0.045):
        p_in = np.array([J1_AXIS[0] + r_in * math.cos(th), J1_AXIS[1] + r_in * math.sin(th), p_high[2]])
        try:
            q_in = line_points(q_high, p_high, p_in, s.d, s.roll, 0.06)[-1][0]
        except RuntimeError:
            continue
        starts.append((q_in, [('line', p_high, p_in, s.d, s.roll)]))
    for q0, pre_steps in starts:
        for p, q, kind in qm['pre']:
            if joint_path_ok(q0, q, True)[0]:
                return pre_steps + [('joint', q)], (p, kind)
        if joint_path_ok(q0, qm['m'], True)[0]:
            return pre_steps + [('joint', qm['m'])], None
    return None, None


def _dvec(th, pitch):
    """수평 각도 th, 아래로 숙인 각 pitch 의 공구 방향"""
    return np.array([math.cos(pitch) * math.cos(th), math.cos(pitch) * math.sin(th), -math.sin(pitch)])


def _polar(P):
    return math.hypot(P[0] - J1_AXIS[0], P[1] - J1_AXIS[1]), math.atan2(P[1] - J1_AXIS[1], P[0] - J1_AXIS[0])


def _xyz(r, th, z):
    return np.array([J1_AXIS[0] + r * math.cos(th), J1_AXIS[1] + r * math.sin(th), z])


def pull_route(s, q_grip, qm, a):
    """'몸 쪽으로 당겨서' M 으로: 쥔 자리에서 pull_lift 만큼 수직으로 들기 → 반지름 방향으로 M 반지름까지 당기기
    (M 높이로, 공구 기울기는 M 쪽으로) → M 반지름·높이의 원호를 따라 M 각도까지. 원호 위 M 앞 ready_dth 지점이 준비 자세 ready_L.
    반환: [(라벨, [(q, dt)])...], ready_L 위치(m). 실패하면 RuntimeError"""
    PM, xM = fk(qm['m'])
    xM = xM / np.linalg.norm(xM)
    rM, thM = _polar(PM)
    pM = math.asin(max(-1.0, min(1.0, -xM[2])))
    rs, ths = _polar(s.G)
    ps = math.asin(max(-1.0, min(1.0, -s.d[2])))
    A = s.G + np.array([0, 0, a.pull_lift])
    B = _xyz(rM, ths, PM[2])
    dth = (thM - ths + math.pi) % (2 * math.pi) - math.pi
    th_r = thM - math.copysign(math.radians(a.ready_dth), dth)          # M 바로 앞 (칸 쪽으로 ready_dth)
    if abs(dth) < math.radians(a.ready_dth):
        th_r = ths
    corridor = [s.G, _xyz((rs + STAND_R0) / 2, ths, s.G[2]), _xyz(STAND_R0, ths, s.G[2])]   # 자기 칸 반지름 통로는 허용

    def seg(q, f, T, allow):
        n = max(3, int(round(T / 0.1)))
        out, prev = [], q
        for i in range(1, n + 1):
            P, d = f(minjerk(i / n))
            q, e, ang = ik(P, d, q, s.roll)
            if e > 1e-3 or ang > 2.0:
                raise RuntimeError(f'당겨오기 경로 IK 실패 (r {_polar(P)[0] * 1000:.0f}, z {P[2] * 1000:.0f} mm)')
            ok, bad = joint_path_ok(prev, q, True, allow)
            if not ok:
                raise RuntimeError(f'당겨오기 경로가 받침대 영역을 지남 ({np.round(bad * 1000)} mm)')
            out.append((q, T / n)); prev = q
        return out, q

    segs, q = [], np.asarray(q_grip, float)
    pts, q = seg(q, lambda u: (s.G + (A - s.G) * u, _dvec(ths, ps)), max(0.5, 1.875 * a.pull_lift / a.slow_speed), corridor)
    segs.append(('수직으로 살짝 들기', pts))
    L = float(np.linalg.norm(B - A))
    pts, q = seg(q, lambda u: (A + (B - A) * u, _dvec(ths, ps + (pM - ps) * u)), max(0.6, 1.875 * L / a.mid_speed), corridor)
    segs.append(('몸 쪽으로 당기기', pts))
    d1 = (th_r - ths + math.pi) % (2 * math.pi) - math.pi
    if abs(d1) > 1e-3:
        pts, q = seg(q, lambda u: (_xyz(rM, ths + d1 * u, PM[2]), _dvec(ths + d1 * u, pM)),
                     max(0.6, 1.875 * abs(d1) / a.arc_vel), ())
        segs.append(('원호 따라 준비 자세로', pts))
    ready = _xyz(rM, th_r, PM[2])
    d2 = (thM - th_r + math.pi) % (2 * math.pi) - math.pi
    pts, q = seg(q, lambda u: (_xyz(rM, th_r + d2 * u, PM[2]), _dvec(th_r + d2 * u, pM)),
                 max(0.8, 1.875 * abs(d2) / (a.arc_vel * 0.5)), ())
    segs.append(('M 으로', pts))
    return segs, ready


def inner_point(s, a):
    """빈손 이동 원 위의 점: 1축에서 a.inner_r, 높이는 쥐는 높이와 a.inner_z 중 낮은 쪽 (낮을수록 가까이 갈 수 있음)"""
    th = math.atan2(s.G[1] - J1_AXIS[1], s.G[0] - J1_AXIS[0])
    z = min(s.G[2], a.inner_z)
    return np.array([J1_AXIS[0] + a.inner_r * math.cos(th), J1_AXIS[1] + a.inner_r * math.sin(th), z])


def waypoints(s, a):
    zs = np.array([0, 0, a.z_safe - s.G[2]])
    return {
        'approach': s.G - a.approach * s.d,                    # 쥐는 높이, 안쪽으로 approach 만큼
        'grip': s.G,
        'high': s.G + zs,                                      # 칸 바로 위, 안전 높이 (소켓 들고 이동)
        'place': s.G + np.array([0, 0, a.release]),
        'retreat': s.G - a.approach * s.d + np.array([0, 0, a.release]),
        'inner': inner_point(s, a),                            # 빈손 이동 원 (1축에서 inner_r, 높이 inner_z)
    }


# 받침대 영역: 1축 기준 반지름 STAND_R0~STAND_R1, 높이 STAND_TOP 아래.
# 실제 칸 위치(티칭/배치값)에서 configure_zone() 이 다시 계산한다.
STAND_R0, STAND_R1, STAND_TOP = 0.168, 0.216, 0.092
STAND_TH0, STAND_TH1 = -math.pi, math.pi
SOCK_ABOVE_GRIP = 0.028     # 쥐는 점 위로 소켓 윗면까지 (소켓 50, 바닥에서 22 mm 를 쥠)
SOCK_BELOW_GRIP = 0.022     # 쥐는 점 아래로 소켓 바닥까지


def configure_zone(slots, a):
    global STAND_R0, STAND_R1, STAND_TOP, STAND_TH0, STAND_TH1
    rs = [np.linalg.norm(s.G[:2] - J1_AXIS) for s in slots]
    ths = [math.atan2(s.G[1] - J1_AXIS[1], s.G[0] - J1_AXIS[0]) for s in slots]
    STAND_TH0, STAND_TH1 = min(ths) - math.radians(12), max(ths) + math.radians(12)   # 받침대 양 끝 + 여유
    gz = max(s.G[2] for s in slots)
    STAND_R0 = min(rs) - 0.022                               # 받침대(Ø32)·소켓 안쪽 가장자리 + 여유
    STAND_R1 = max(rs) + 0.026
    STAND_TOP = gz + SOCK_ABOVE_GRIP + 0.007                  # 이웃 소켓 윗면 + 여유
    if a.z_safe is None:                                      # 들고 이동할 때 소켓 바닥이 이웃 윗면보다 23 mm 위 (처짐 여유)
        a.z_safe = gz + SOCK_ABOVE_GRIP + SOCK_BELOW_GRIP + 0.030   # 처짐 여유 포함 30 mm
    print(f'받침대 영역: r {STAND_R0*1000:.0f}~{STAND_R1*1000:.0f} mm, 각도 {math.degrees(STAND_TH0):.0f}~{math.degrees(STAND_TH1):.0f}°, '
          f'높이 {STAND_TOP*1000:.0f} mm 아래 / '
          f'안전 높이 z_safe {a.z_safe*1000:.0f} mm')


def link5_frame(q):
    R, p = np.eye(3), np.zeros(3)
    for (xyz, axis), a in zip(CHAIN, q):
        p = p + R @ np.array(xyz)
        R = R @ _rot(axis, a)
    return R, p


def check_points(q, carrying):
    """그리퍼·손목·(들고 있으면) 소켓의 대표점들. 소켓: 쥐는 점이 소켓 바닥 위 22 mm, 지름 25, 높이 50"""
    R, p = link5_frame(q)
    tip = p + R @ TIP
    x, y = R[:, 0], R[:, 1]
    pts = [p, tip, tip + 0.007 * x]
    for sgn in (1, -1):                                       # 열린 손가락 바깥 (닫히는 방향 ±26 mm)
        pts += [tip + sgn * 0.026 * y, tip + sgn * 0.026 * y - 0.02 * x]
    if carrying:
        for dz in (-SOCK_BELOW_GRIP, SOCK_ABOVE_GRIP):                             # 소켓 바닥·윗면
            for ang in np.linspace(0, 2 * np.pi, 8, endpoint=False):
                pts.append(tip + np.array([0.0125 * math.cos(ang), 0.0125 * math.sin(ang), dz]))
    return pts


def joint_path_ok(q_from, q_to, carrying, allow_slots=()):
    """관절 보간 경로가 받침대 영역(허용된 칸 주변 제외)을 침범하는지 검사"""
    for u in np.linspace(0, 1, 41):
        q = q_from + (q_to - q_from) * u
        for pt in check_points(q, carrying):
            r = np.linalg.norm(pt[:2] - J1_AXIS)
            th = math.atan2(pt[1] - J1_AXIS[1], pt[0] - J1_AXIS[0])
            if STAND_R0 < r < STAND_R1 and pt[2] < STAND_TOP and STAND_TH0 < th < STAND_TH1:
                if not any(np.linalg.norm(pt[:2] - g[:2]) < 0.045 for g in allow_slots):
                    return False, pt
    return True, None


def solve_all(slots, a, verbose=True):
    ok = True
    table = {}
    for s in slots:
        wp = waypoints(s, a)
        table[s.name] = {}
        for k, pt in wp.items():
            q, e, ang = ik(pt, s.d, s.seed, s.roll)
            good = e < 1e-3 and ang < 2.0
            ok &= good
            table[s.name][k] = q
            if verbose:
                r = np.linalg.norm(pt[:2] - J1_AXIS) * 1000
                print(f'  {s.name:6s} {k:8s} r {r:6.1f} z {pt[2]*1000:6.1f} mm  '
                      f'오차 {e*1000:5.2f} mm {ang:4.1f}°  {"OK" if good else "!! 실패"}')
    return ok, table


def minjerk(u):
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def line_points(q_from, p_from, p_to, d, roll, speed, step_t=0.1):
    """직선(카테시안) 경로. 시간은 min-jerk(천천히 출발·정지), 0.1 s 간격으로 IK. 반환: [(q, dt)]
    최고 속도가 speed 가 되도록 전체 시간 T = 1.875 * 거리 / speed"""
    dist = float(np.linalg.norm(p_to - p_from))
    T = max(0.4, 1.875 * dist / speed)
    n = max(3, int(round(T / step_t)))
    pts, q = [], q_from
    for i in range(1, n + 1):
        p = p_from + (p_to - p_from) * minjerk(i / n)
        q, e, ang = ik(p, d, q, roll)
        if e > 1e-3 or ang > 2.0:
            raise RuntimeError(f'직선 경로 IK 실패 (오차 {e*1000:.1f} mm, {ang:.1f}°)')
        pts.append((q, T / n))
    return pts


def arc_points(q_from, th0, th1, r, z, roll, ang_speed, step_t=0.1):
    """1축 중심 반지름 r, 높이 z 의 원호를 따라 th0→th1 (min-jerk), 공구는 항상 바깥(반지름) 방향"""
    T = max(0.5, 1.875 * abs(th1 - th0) / ang_speed)
    n = max(3, int(round(T / step_t)))
    pts, q = [], q_from
    for i in range(1, n + 1):
        th = th0 + (th1 - th0) * minjerk(i / n)
        p = np.array([J1_AXIS[0] + r * math.cos(th), J1_AXIS[1] + r * math.sin(th), z])
        q, e, ang = ik(p, radial(p), q, roll)
        if e > 1e-3 or ang > 2.0:
            raise RuntimeError(f'원호 경로 IK 실패 (오차 {e*1000:.1f} mm)')
        pts.append((q, T / n))
    return pts


# ---------------------------------------------------------------- ROS 실행부
def run(args, slots):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    class Exec(Node):
        def __init__(self):
            super().__init__('omx_left_pickplace')
            self.js = None
            self.create_subscription(JointState, args.js_topic, lambda m: setattr(self, 'js', dict(zip(m.name, m.position))), 10)
            self.ac = ActionClient(self, FollowJointTrajectory, args.action)
            self.cam = None                  # 탑캠 빈칸 판정 (/left_cell/slots)
            if args.auto_slots:
                from std_msgs.msg import String
                import json as _json
                self.create_subscription(String, args.slots_topic,
                                         lambda m: setattr(self, 'cam', (time.time(), _json.loads(m.data))), 10)
            self.grip_cmd = None
            self.arm_cmd = None              # 마지막으로 명령한 팔 목표 (처짐 누적 방지: 측정값이 아니라 이걸 유지)
            self.bias = np.zeros(5)          # 중력 처짐 보정량 (목표 - 실제 를 누적)
            self.bias_applied = np.zeros(5)  # 지금 명령에 실제로 들어가 있는 보정량

        def wait_js(self):
            t0 = time.time()
            while self.js is None or not all(j in self.js for j in ARM + [GRIP]):
                rclpy.spin_once(self, timeout_sec=0.1)
                if time.time() - t0 > 3.0:
                    print(f'  ... {args.js_topic} 를 못 받는 중 (팔로워 launch 가 켜져 있는지, '
                          'ROS_DOMAIN_ID / ROS_AUTOMATIC_DISCOVERY_RANGE 가 같은지 확인)')
                    t0 = time.time()

        def q_now(self):
            self.wait_js()
            return np.array([self.js[j] for j in ARM]), self.js[GRIP]

        def send(self, pts, label, settle=False):
            """pts: [(q_arm or None, grip or None, dt)] 누적 시간으로 하나의 궤적
            q_arm 이 None 이면 '마지막 명령값'을 유지 (측정값을 다시 명령하면 처짐이 누적됨)"""
            if args.step:
                flush_stdin()
                input(f'\n  [Enter] {label} ')
            q_cur, g_cur = self.q_now()
            if self.grip_cmd is None:
                self.grip_cmd = g_cur
            if self.arm_cmd is None:
                self.arm_cmd = q_cur
            traj = JointTrajectory()
            traj.joint_names = ARM + [GRIP]
            # 목표 목록 만들기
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
            b0 = self.bias_applied
            b1 = self.bias if args.sag_comp else np.zeros(5)
            # 처짐 보정량은 궤적 동안 서서히 바뀌게 (계단 변화 → 떨림 방지)
            cmd = [(tk, qk + b0 + (b1 - b0) * minjerk(tk / T if T > 0 else 1.0), gk) for tk, qk, gk in seq]
            for k in range(1, len(cmd)):
                tk, qk, gk = cmd[k]
                if k == len(cmd) - 1:
                    vq, vg = np.zeros(5), 0.0                       # 끝에서 정지
                else:
                    tp, qp, gp = cmd[k - 1]
                    tn, qn, gn = cmd[k + 1]
                    vq, vg = (qn - qp) / (tn - tp), (gn - gp) / (tn - tp)
                pt = JointTrajectoryPoint()
                pt.positions = [float(v) for v in qk] + [float(gk)]
                pt.velocities = [float(v) for v in vq] + [float(vg)]
                pt.time_from_start = Duration(sec=int(tk), nanosec=int((tk % 1) * 1e9))
                traj.points.append(pt)
            self.bias_applied = b1
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj
            while not self.ac.wait_for_server(timeout_sec=3.0):
                print(f'  ... 액션 서버 {args.action} 를 못 찾는 중 (ros2 action list 로 확인)')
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
            code = rf.result().result.error_code
            if code != 0:
                raise RuntimeError(f'{label}: 실행 오류 code={code}')
            self.arm_cmd = last_q
            time.sleep(0.15)
            q_act, _ = self.q_now()
            err = last_q - q_act
            print(f'  ✓ {label} ({T:.1f}s)  처짐 j2 {math.degrees(err[1]):+.1f}° j3 {math.degrees(err[2]):+.1f}° '
                  f'j4 {math.degrees(err[3]):+.1f}°  끝 높이오차 {(fk(last_q)[0][2] - fk(q_act)[0][2]) * 1000:+.1f} mm')
            if args.sag_comp:
                self.bias = np.clip(self.bias + args.sag_gain * err, -0.12, 0.12)
                if settle and np.max(np.abs(err)) > math.radians(0.3):
                    step_bak, args.step = args.step, False
                    try:
                        self.send([(last_q, None, 0.6)], f'{label} (처짐 보정)', settle=(settle == True) and 2)
                    finally:
                        args.step = step_bak
            return last_q

        def joint_move(self, q_to, label, vel, carrying):
            q_cur, _ = self.q_now()
            q_start = self.arm_cmd if self.arm_cmd is not None else q_cur   # 명령 기준 (처짐은 보정이 따라잡음)
            ok, bad = joint_path_ok(q_start, q_to, carrying)
            if not ok:
                raise RuntimeError(f'{label}: 관절 경로가 받침대 영역을 지남 (점 {np.round(bad * 1000)} mm). '
                                   '텔레옵으로 팔을 받침대 안쪽으로 옮긴 뒤 다시 실행하세요.')
            T = max(0.5, 1.875 * float(np.max(np.abs(q_to - q_start))) / vel)   # 최고 속도 = vel
            n = max(3, int(round(T / 0.1)))
            pts = [(q_start + (q_to - q_start) * minjerk(i / n), None, T / n) for i in range(1, n + 1)]
            return self.send(pts, label)

        def line(self, s, p_from, p_to, speed, label, settle=False):
            q_cur, _ = self.q_now()
            pts = line_points(q_cur, p_from, p_to, s.d, s.roll, speed)
            return self.send([(q, None, dt) for q, dt in pts], label, settle=settle)

        def goto_inner(self, s, label):
            """빈손 이동: (필요하면) 지금 위치에서 반지름 방향으로 안쪽 원까지 → 안쪽 원을 따라 원호로 s 칸 각도까지"""
            q0 = self.arm_cmd if self.arm_cmd is not None else self.q_now()[0]
            p0, _ = fk(q0)
            th0 = math.atan2(p0[1] - J1_AXIS[1], p0[0] - J1_AXIS[0])
            target = inner_point(s, args)
            th1 = math.atan2(target[1] - J1_AXIS[1], target[0] - J1_AXIS[0])
            p_in = np.array([J1_AXIS[0] + args.inner_r * math.cos(th0), J1_AXIS[1] + args.inner_r * math.sin(th0), target[2]])
            if np.linalg.norm(p0 - p_in) > 0.004:
                try:                                          # 수평 자세면 반지름 방향 직선으로
                    pts = line_points(q0, p0, p_in, radial(p_in), q0[4], args.mid_speed)
                    self.send([(q, None, dt) for q, dt in pts], f'{label}: 반지름 방향으로 안쪽 원까지')
                except RuntimeError:                          # 수평이 아닌 시작 자세 → 접은 자세 거쳐 관절 이동
                    seed = np.array(s.seed, float); seed[0] = th0
                    q_in, e, ang = ik(p_in, radial(p_in), seed, s.roll)
                    if e > 1e-3 or ang > 2.0:
                        raise RuntimeError(f'{label}: 안쪽 원 시작점 IK 실패')
                    q_tuck = np.array([q0[0], -1.55, 1.45, 1.45, 0.0])     # 몸 쪽으로 접은 자세 (손끝이 베이스 근처)
                    if not joint_path_ok(q0, q_in, False)[0]:
                        self.joint_move(q_tuck, f'{label}: 팔 접기', args.fast_vel * 0.6, carrying=False)
                    self.joint_move(q_in, f'{label}: 안쪽 원으로', args.fast_vel * 0.6, carrying=False)
                q0 = self.arm_cmd
            if abs(th1 - th0) > math.radians(0.5):
                pts = arc_points(q0, th0, th1, args.inner_r, target[2], s.roll, args.arc_vel)
                self.send([(q, None, dt) for q, dt in pts], f'{label}: 안쪽 원 따라 이동')

        def cam_state(self, wait=3.0, fresh=1.0):
            """탑캠 판정 (occupied 리스트). 최근 fresh 초 안의 메시지만 사용"""
            t0 = time.time()
            while time.time() - t0 < wait:
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.cam and time.time() - self.cam[0] < fresh:
                    return [bool(v) for v in self.cam[1]['occupied']]
            return None

        def gripper(self, g, label, dt=0.8):
            return self.send([(None, g, dt)], label)

    rclpy.init()
    node = Exec()
    print('연결 확인 중...')
    q0, g0 = node.q_now()
    print(f'  /joint_states OK  현재 그리퍼 {g0:.3f}')
    while not node.ac.wait_for_server(timeout_sec=3.0):
        print(f'  ... 액션 서버 {args.action} 를 못 찾는 중 (ros2 action list 로 확인)')
    print('  액션 서버 OK')
    _, table = solve_all(slots, args, verbose=False)
    occupied = [i + 1 not in args.empty for i in range(len(slots))]
    if args.auto_slots:
        st = node.cam_state(wait=5.0)
        if st is None:
            print(f'정지: {args.slots_topic} 를 못 받음 (omx_slot_cam.py run --ros 실행 중인지 확인)')
            node.destroy_node(); rclpy.shutdown(); return
        occupied = st[:len(slots)]
        print('탑캠 판정 사용')
    print(f'시작 상태: ' + ' '.join(f'{s.name}={"●" if o else "○"}' for s, o in zip(slots, occupied)))
    def cam_check(idx, want, when):
        if not args.auto_slots:
            return True
        time.sleep(args.cam_wait)                         # 팔이 카메라 앞에서 비켜나고 판정이 안정될 때까지
        st = node.cam_state()
        if st is None:
            print('    (탑캠 판정 없음 → 확인 생략)')
            return True
        ok = st[idx] == want
        print(f"    탑캠 {when}: slot{idx + 1} {'있음' if st[idx] else '없음'} → {'OK' if ok else '불일치'}")
        return ok

    def pick(si, wi, lift=True):
        node.gripper(args.g_open, '그리퍼 열기')
        node.goto_inner(si, f'{si.name} 안쪽 원으로 (빈손)')
        node.line(si, wi['inner'], wi['approach'], args.mid_speed, '접근점으로')
        node.line(si, wi['approach'], wi['grip'], args.slow_speed, '반지름 방향 진입', settle=True)
        node.gripper(args.g_close, '쥐기', dt=1.0)
        time.sleep(0.4)
        _, g = node.q_now()
        print(f'    그리퍼 {g:.3f} rad (헛잡음 기준 < {args.g_miss})')
        if g < args.g_miss:
            node.gripper(args.g_open, '헛잡음 → 열기')
            node.line(si, wi['grip'], wi['approach'], args.slow_speed, '빠지기')
            raise RuntimeError(f'{si.name} 헛잡음: 소켓이 없거나 위치가 어긋남. 멈춤.')
        if lift:
            node.line(si, wi['grip'], wi['high'], args.slow_speed, '수직으로 안전 높이까지 들기')

    def place(sj, wj):
        node.line(sj, wj['high'], wj['place'], args.slow_speed, '수직으로 내려놓기 (3 mm 위)', settle=True)
        time.sleep(0.3)
        node.gripper(args.g_open, '놓기')
        node.line(sj, wj['place'], wj['retreat'], args.slow_speed, '반지름 방향 빠지기')
        node.line(sj, wj['retreat'], wj['inner'], args.mid_speed, '안쪽 원으로 빠지기')

    def wait_for_socket():
        print('\n대기: 칸에 소켓이 놓이길 기다리는 중... (Ctrl+C 종료)')
        while True:
            st = node.cam_state(wait=1.0)
            if st and any(st):
                return st
            time.sleep(0.3)

    try:
        if args.mode == 'hold':                              # 카메라 없이: 빈손으로 M → 손으로 소켓 넣기 → 쥐고 대기 → r 로 놓기
            ms, msrc = m_slot(args)
            wm, qm = m_points(ms, args)
            q_home = np.array(args.home, float)
            print(f'M: {np.round(ms.G * 1000)} mm ({msrc})')
            node.gripper(args.g_open, '그리퍼 열기')
            node.joint_move(q_home, '홈으로', args.fast_vel * 0.6, carrying=False)
            node.joint_move(qm['m'], 'M 자세로 (빈손)', args.fast_vel * 0.4, carrying=False)
            flush_stdin()
            input('\n  M 자세 도착. 소켓을 그리퍼 사이에 손으로 넣고 Enter → 쥐기 ')
            node.gripper(args.g_close, '쥐기', dt=1.0)
            time.sleep(0.4)
            print(f'    그리퍼 {node.q_now()[1]:.3f} rad')
            print('  오른팔 티칭(M_insert_above, M_insert) 하고, 오른팔을 먼저 위로 뺀 다음 r 로 놓기')
            ask_release()
            node.gripper(args.g_open, '놓기')
            if 'm_drop' in qm:
                T = max(1.0, 1.875 * args.m_drop / args.slow_speed)
                n = len(qm['m_drop'])
                node.send([(qm['m_drop'][k], None, T / n) for k in range(n)], f'M 에서 아래로 {args.m_drop * 1000:.0f} mm 빠지기')
            node.joint_move(q_home, '홈으로 (아래에서)', args.fast_vel * 0.6, carrying=False)
            return
        if args.mode == 'serve':                             # 홈 대기 → 집기 → M → Enter → 놓기 → 다음/홈
            ms, msrc = m_slot(args)
            wm, qm = m_points(ms, args)
            q_home = np.array(args.home, float)
            print(f'M: {np.round(ms.G * 1000)} mm ({msrc}), 홈: {np.round(np.degrees(q_home))}°')
            node.joint_move(q_home, '홈으로', args.fast_vel * 0.6, carrying=False)
            at_home = True
            while True:
                st = wait_for_socket() if at_home else node.cam_state()
                if not st or not any(st):
                    node.joint_move(q_home, '홈으로', args.fast_vel * 0.6, carrying=False)
                    at_home = True
                    continue
                i = st.index(True)                                   # 있는 칸 중 번호가 가장 작은 칸
                si = slots[i]
                wi = waypoints(si, args)
                print(f'\n=== {si.name} 의 소켓을 M 으로 ===')
                at_home = False
                if args.carry == 'pull':                             # 쥐고 → 몸 쪽으로 당겨서 낮게 원호 → M
                    pick(si, wi, lift=False)
                    segs, ready = pull_route(si, node.arm_cmd, qm, args)
                    for k_, (lab, pts) in enumerate(segs):
                        if lab == 'M 으로' and args.ready_wait:
                            flush_stdin()
                            input(f'\n  [준비 자세 ready_L] 손끝 {np.round(ready * 1000)} mm 에서 대기. Enter 를 누르면 M 으로 ')
                        node.send([(q_, None, dt) for q_, dt in pts], lab, settle=(lab == 'M 으로'))
                    ask_release()
                    node.gripper(args.g_open, '놓기')
                    if 'm_drop' in qm:
                        T = max(1.0, 1.875 * args.m_drop / args.slow_speed)
                        n = len(qm['m_drop'])
                        node.send([(qm['m_drop'][k], None, T / n) for k in range(n)], f'M 에서 아래로 {args.m_drop * 1000:.0f} mm 빠지기')
                    node.joint_move(q_home, '홈으로 (아래에서)', args.fast_vel * 0.6, carrying=False)
                    at_home = True
                    continue
                pick(si, wi)
                route, p_pre = m_route(node.arm_cmd, wi['high'], si, qm)
                if route is None:
                    raise RuntimeError(f'{si.name} 위 → M 경로를 못 찾음 (--plan-only 로 확인)')
                for st_ in route:
                    if st_[0] == 'line':
                        node.line(si, st_[1], st_[2], args.mid_speed, '받침대 안쪽으로 빠지기')
                    else:
                        node.joint_move(st_[1], 'M 앞으로 이동', args.fast_vel * 0.7, carrying=True)
                if args.ready_wait:                                  # 준비 자세(모든 칸 경로가 만나는 M 위 경유점)에서 대기
                    p_r, _ = fk(node.arm_cmd)
                    flush_stdin()
                    input(f'\n  [준비 자세 ready_L] 손끝 {np.round(p_r * 1000)} mm 에서 대기. Enter 를 누르면 M 으로 ')
                if p_pre is not None and p_pre[1] == 'line':
                    node.line(ms, p_pre[0], wm['m'], args.slow_speed, 'M 으로 들어가기', settle=True)
                elif p_pre is not None:
                    node.joint_move(qm['m'], 'M 으로 들어가기', args.fast_vel * 0.3, carrying=True)
                ask_release()
                node.gripper(args.g_open, '놓기')
                if 'm_drop' in qm:                                   # 아래로만 빠짐 (오른팔이 위에 있음)
                    T = max(1.0, 1.875 * args.m_drop / args.slow_speed)
                    n = len(qm['m_drop'])
                    node.send([(qm['m_drop'][k], None, T / n) for k in range(n)], f'M 에서 아래로 {args.m_drop * 1000:.0f} mm 빠지기')
                node.joint_move(q_home, '홈으로 (아래에서)', args.fast_vel * 0.6, carrying=False)
                at_home = True
        if args.mode == 'lift':                              # 각 칸: 집기 → 들기 → 같은 칸에 내려놓기
            order = [i for i in range(len(slots)) if occupied[i]]
            for rnd in range(args.cycles):
                for i in order:
                    si = slots[i]
                    wi = waypoints(si, args)
                    if not cam_check(i, True, '집기 전'):
                        print(f'    {si.name} 비어 있음 → 건너뜀')
                        continue
                    print(f'\n=== {rnd + 1}/{args.cycles} 회차: {si.name} 들었다 내려놓기 ===')
                    pick(si, wi)
                    time.sleep(args.hold)
                    place(si, wi)
                    if not cam_check(i, True, '놓은 뒤'):
                        raise RuntimeError(f'{si.name} 에 놓았는데 탑캠에서 안 보임. 확인 필요.')
            print('\n완료')
            return
        for cyc in range(args.cycles):
            if args.only:                                   # 두 칸 사이 왕복
                a_, b_ = args.only[0] - 1, args.only[1] - 1
                i, j = (a_, b_) if cyc % 2 == 0 else (b_, a_)
            else:
                j = occupied.index(False)                   # 빈 칸
                i = (j + 1) % len(slots)                    # 다음 칸에서 꺼냄 → 빈 칸이 한 칸씩 돎
                while not occupied[i]:
                    i = (i + 1) % len(slots)
            si, sj = slots[i], slots[j]
            wi, wj = waypoints(si, args), waypoints(sj, args)
            print(f'\n=== {cyc + 1}/{args.cycles}: {si.name} → {sj.name} ===')
            if not cam_check(i, True, '집기 전') or not cam_check(j, False, '놓을 칸'):
                raise RuntimeError('탑캠 판정이 예상 상태와 다름. 칸 상태를 확인하세요.')
            pick(si, wi)
            node.joint_move(table[sj.name]['high'], f'{sj.name} 위로 이동', args.fast_vel, carrying=True)
            place(sj, wj)
            if not cam_check(j, True, '놓은 뒤'):
                raise RuntimeError(f'{sj.name} 에 놓았는데 탑캠에서 안 보임. 확인 필요.')
            occupied[i], occupied[j] = False, True
            print('상태: ' + ' '.join(f'{s.name}={"●" if o else "○"}' for s, o in zip(slots, occupied)))
    except KeyboardInterrupt:
        print('\n중단: 현재 궤적 취소')
    except RuntimeError as e:
        print(f'\n정지: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--plan-only', action='store_true', help='로봇 없이 경로·IK 검사만')
    ap.add_argument('--step', action='store_true', help='동작마다 Enter')
    ap.add_argument('--cycles', type=int, default=1, help='swap: 옮기기 횟수 / lift: 전체 칸을 도는 회차 수')
    ap.add_argument('--mode', choices=['swap', 'lift', 'serve', 'hold'], default='swap',
                    help='swap: 빈 칸으로 옮기기 / lift: 각 칸 들었다 같은 칸에 / serve: 홈 대기→소켓 생기면 M 으로, Enter 로 놓기 / hold: 카메라 없이 빈손으로 M 가서 손으로 소켓 넣고 쥐고 대기')
    ap.add_argument('--m', type=float, nargs=3, default=[0.150, -0.120, 0.070], metavar=('X', 'Y', 'Z'),
                    help='M 지점 (왼팔 베이스 기준, m). 티칭에 M_hold 가 있으면 그걸 씀')
    ap.add_argument('--m-from-args', action='store_true', help='티칭 M_hold 대신 --m 좌표 사용')
    ap.add_argument('--ready-wait', action='store_true', help='serve: 준비 자세 ready_L 에서 멈추고 Enter 기다림')
    ap.add_argument('--carry', choices=['pull', 'high'], default='pull',
                    help='serve 에서 소켓 들고 M 까지: pull = 쥐고 몸 쪽으로 당겨서 M 높이 원호로 (기본) / '
                         'high = 위로 들어서 M 위 72 mm 경유')
    ap.add_argument('--pull-lift', type=float, default=0.012, help='pull: 쥔 자리에서 먼저 수직으로 드는 높이 (m)')
    ap.add_argument('--ready-dth', type=float, default=12.0,
                    help='pull: 준비 자세 ready_L = M 앞 원호 위 이 각도 (deg). 12° 면 받침대 영역 밖이라 홈에서 바로 갈 수 있음')
    ap.add_argument('--m-drop', type=float, default=0.045, help='serve: M 에서 놓은 뒤 아래로 빠지는 거리 (m)')
    ap.add_argument('--home', type=float, nargs=5, default=[0.0, -1.55, 1.45, 1.45, 0.0],
                    help='홈 자세 관절값 (rad). 기본: 몸 쪽으로 접은 자세')
    ap.add_argument('--hold', type=float, default=0.5, help='lift 모드: 들고 있는 시간 (s)')
    ap.add_argument('--teach', default=None, help='teach_left.yaml (slotN_grip 사용)')
    ap.add_argument('--empty', type=int, nargs='*', default=[], help='처음에 빈 칸 번호 (기본: 다 차 있음. 예: --empty 5)')
    ap.add_argument('--auto-slots', action='store_true', help='탑캠 판정(/left_cell/slots)으로 빈 칸 확인')
    ap.add_argument('--slots-topic', default='/left_cell/slots')
    ap.add_argument('--cam-wait', type=float, default=1.0, help='탑캠 확인 전 대기 (s)')
    ap.add_argument('--grip-dz', type=float, default=0.0, help='모든 칸 쥐는 높이 보정 (m, +면 위로)')
    ap.add_argument('--slot-dz', type=float, nargs=5, default=None, help='칸별 쥐는 높이 보정 5개 (m)')
    ap.add_argument('--grip-dr', type=float, default=0.0, help='모든 칸 더 깊이 들어가서 쥐기 (m, +면 바깥쪽으로 더)')
    ap.add_argument('--slot-dr', type=float, nargs=5, default=None, help='칸별 깊이 보정 5개 (m)')
    ap.add_argument('--only', type=int, nargs=2, default=None, metavar=('FROM', 'TO'),
                    help='이 두 칸 사이만 왔다갔다 (예: --only 2 1 → 2번에서 집어 1번에 놓기)')
    # 배치 (티칭 파일이 없을 때)
    ap.add_argument('--radius', type=float, default=0.190, help='1축~슬롯 중심 (m)')
    ap.add_argument('--angles', type=float, nargs='+', default=[14, 28, 42, 56, 70], help='슬롯 각도 (deg, 앞=0, 왼쪽+)')
    ap.add_argument('--grip-z', type=float, default=0.054, help='쥐는 높이: 받침대 35 - 포켓 3 + 22 (m)')
    # 경로
    ap.add_argument('--z-safe', type=float, default=None, help='안전 높이 (손가락 끝, m). 기본: 칸 쥐는 높이 + 66 mm')
    ap.add_argument('--approach', type=float, default=0.030, help='접근점: 쥐는 점에서 안쪽으로 (m)')
    ap.add_argument('--release', type=float, default=0.003, help='놓는 높이: 포켓 위 (m)')
    ap.add_argument('--inner-r', type=float, default=0.160, help='빈손 이동 원 반지름: 1축에서 (m)')
    ap.add_argument('--inner-z', type=float, default=0.058, help='빈손 이동 원 높이 상한 (m)')
    ap.add_argument('--slow-speed', type=float, default=0.045, help='칸 근처 직선 최고 속도 (m/s)')
    ap.add_argument('--mid-speed', type=float, default=0.132, help='그 밖의 직선 최고 속도 (m/s)')
    ap.add_argument('--fast-vel', type=float, default=1.98, help='관절 이동 최고 속도 (rad/s)')
    ap.add_argument('--arc-vel', type=float, default=1.76, help='안쪽 원 원호 이동 최고 각속도 (rad/s)')
    # 그리퍼 (ROS rad, 실측: 열림 0.282 / 쥠 0.120)
    ap.add_argument('--g-open', type=float, default=0.28)
    ap.add_argument('--g-close', type=float, default=0.0, help='닫기 목표 (전류 제한으로 물체에서 멈춤)')
    ap.add_argument('--g-miss', type=float, default=0.09, help='이 값보다 더 닫히면 헛잡음')
    ap.add_argument('--no-sag-comp', dest='sag_comp', action='store_false', help='중력 처짐 보정 끄기')
    ap.add_argument('--sag-gain', type=float, default=0.8, help='처짐 보정 반영 비율 (0~1)')
    ap.add_argument('--action', default='/arm_controller/follow_joint_trajectory')
    ap.add_argument('--js-topic', default='/joint_states')
    ap.add_argument('--domain', type=int, default=96, help='이 ROS_DOMAIN_ID 가 아니면 안 움직임 (왼팔 팔로워 96)')
    ap.add_argument('--no-domain-check', action='store_true')
    args = ap.parse_args()
    dom = os.environ.get('ROS_DOMAIN_ID', '0')
    if not getattr(args, 'plan_only', False) and not args.no_domain_check and dom != str(args.domain):
        sys.exit(f'정지: ROS_DOMAIN_ID={dom} (왼팔은 {args.domain}). export ROS_DOMAIN_ID={args.domain} 후 다시 실행')

    if args.mode == 'serve':
        args.auto_slots = True
    slots = slots_from_teach(args.teach, args) if args.teach else slots_from_layout(args)
    for s in slots:                                           # 쥐는 높이 보정 (전체 / 칸별)
        k = int(s.name[4:]) - 1
        dz = args.grip_dz + (args.slot_dz[k] if args.slot_dz else 0.0)
        dr = args.grip_dr + (args.slot_dr[k] if args.slot_dr else 0.0)
        s.G = s.G + np.array([0, 0, dz]) + dr * s.d          # 반지름 방향(바깥, +)으로 더 들어가서 쥐기
    if args.only:
        print(f'칸 {args.only} 만 사용')
    configure_zone(slots, args)
    print('경로 검사 (손가락 끝 기준, 1축 중심에서 거리 r)')
    ok, _ = solve_all(slots, args)
    if not ok:
        sys.exit('IK 실패한 경유점이 있음. 배치나 높이를 확인하세요.')
    print('모든 경유점 OK')
    _, table = solve_all(slots, args, verbose=False)
    bad = 0
    for si in slots:                                          # 직선 구간
        w = waypoints(si, args)
        for f, to in (('inner', 'approach'), ('approach', 'grip'), ('grip', 'high'), ('high', 'place'),
                      ('place', 'retreat'), ('retreat', 'inner')):
            try:
                line_points(table[si.name][f], w[f], w[to], si.d, si.roll, 0.015)
            except RuntimeError as e:
                bad += 1; print(f'  !! {si.name} {f}->{to}: {e}')
    for si in slots:                                          # 관절 구간 (모든 칸 쌍)
        for sj in slots:
            if si is sj:
                continue
            ok1, p1 = joint_path_ok(table[si.name]['high'], table[sj.name]['high'], True)
            try:
                ti, tj = inner_point(si, args), inner_point(sj, args)
                arc_points(table[sj.name]['inner'], math.atan2(tj[1] - J1_AXIS[1], tj[0] - J1_AXIS[0]),
                           math.atan2(ti[1] - J1_AXIS[1], ti[0] - J1_AXIS[0]), args.inner_r, ti[2], si.roll, 0.4)
                ok2, p2 = True, None
            except RuntimeError as e:
                ok2, p2 = False, str(e)
            if not (ok1 and ok2):
                bad += 1
                print(f'  !! {si.name}->{sj.name}: 들고 이동 {"OK" if ok1 else p1}, 빈손 이동 {"OK" if ok2 else p2}')
    ms, msrc = m_slot(args)
    try:
        wm, qm = m_points(ms, args)
        print(f'  M  r {np.linalg.norm(ms.G[:2] - J1_AXIS)*1000:.1f} z {ms.G[2]*1000:.1f} mm ({msrc}), 공구 기울기 '
              f'{math.degrees(math.asin(max(-1, min(1, -ms.d[2])))):.0f}° 아래 / '
              + f'경유점 후보 {len(qm["pre"])}개')
        for si in slots:
            route, p_pre = m_route(table[si.name]['high'], waypoints(si, args)['high'], si, qm)
            if route is None:
                bad += 1; print(f'  !! {si.name} 위 → M: 받침대를 피하는 경로 없음')
                continue
            desc = ' → '.join('안쪽 직선' if st_[0] == 'line' else '관절 이동' for st_ in route)
            if p_pre is not None:
                pp, kind = p_pre
                desc += f' → 경유점(M 위 {(pp[2] - ms.G[2]) * 1000:.0f} mm, '\
                        f'뒤 {np.linalg.norm((pp - ms.G)[:2]) * 1000:.0f} mm) → ' + ('직선' if kind == 'line' else '천천히 관절 이동')
            print(f'     {si.name} → M: {desc}')
            if p_pre is not None:
                q_r = [st_[1] for st_ in route if st_[0] == 'joint'][-1]
                ready_txt = (f'  준비 자세 ready_L (모든 칸 공통): 손끝 {np.round(p_pre[0] * 1000, 1)} mm, '
                             f'관절 {np.round(q_r, 4).tolist()} rad')
        if args.carry == 'pull':
            print('  [pull] 쥐고 → 12 mm 들기 → 몸 쪽으로 당기기 → M 높이 원호 → M')
            ready = None
            for si in slots:
                try:
                    segs, ready = pull_route(si, table[si.name]['grip'], qm, args)
                    print(f'     {si.name}: OK (약 {sum(dt for _, p in segs for _, dt in p):.1f} s)')
                except RuntimeError as e:
                    bad += 1; print(f'  !! {si.name}: {e}')
            if ready is not None:
                print(f'  준비 자세 ready_L: 손끝 {np.round(ready * 1000, 1)} mm (M 앞 원호 {args.ready_dth:.0f}°, M 과 같은 높이)')
        elif 'ready_txt' in dir():
            print(ready_txt)
        q_end = qm['m_drop'][-1] if 'm_drop' in qm else qm['m']
        okh, _ = joint_path_ok(q_end, np.array(args.home, float), False)
        if not okh:
            bad += 1; print('  !! M → 홈 경로가 받침대 영역을 지남')
        # 홈으로 가는 동안 M(완성품) 바로 위아래 30 mm 안에서 소켓 바닥 높이 위로 다시 올라오는지
        hit = None
        qh = np.array(args.home, float)
        for u in np.linspace(0, 1, 41):
            R, p = link5_frame(q_end + (qh - q_end) * u)
            for pt in (p, p + R @ TIP + R @ np.array([0, 0, 0.0155])):
                if np.linalg.norm(pt[:2] - ms.G[:2]) < 0.03 and pt[2] > ms.G[2] - SOCK_BELOW_GRIP - 0.005:
                    hit = pt
        print('  놓은 뒤: ' + (f'아래로 {args.m_drop * 1000:.0f} mm' if 'm_drop' in qm else '바로') + ' → 홈'
              + (f'  !! 완성품 근처로 올라옴 {np.round(hit * 1000)} mm' if hit is not None else ' (완성품 아래로 빠짐 OK)'))
        if hit is not None:
            bad += 1
    except RuntimeError as e:
        bad += 1; print(f'  !! {e}')
    print('경로 검사 ' + ('OK' if bad == 0 else f'문제 {bad}건'))
    if args.plan_only or bad:
        return
    run(args, slots)


if __name__ == '__main__':
    main()
