"""도킹 계산 파이썬 ↔ C++ 비교용 정답 만들기 (12-15 D107, 도킹 C++ 전환).

파이썬 dock_core 가 '정답'. 임의 입력을 많이 만들어 결과를 mobile_robot_docking/test/dock_golden.json 에 적는다.
C++ gtest(test_dock_core)는 같은 파일을 읽어 결과가 같은지 본다 (실수 1e-9). 파이썬을 바꾸면:
  python3 tests/dock_golden.py        (다시 만들기)  → pytest 가 파일과 같은지 확인
"""
import json
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'mobile_robot_docking'))

from mobile_robot_docking import dock_core as dc  # noqa: E402
from mobile_robot_docking import scan_match as sm  # noqa: E402

OUT = os.path.join(ROOT, 'mobile_robot_docking', 'test', 'dock_golden.json')
KEYS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')


def rrec(rng, angle_edge=False):
    r = {'x': rng.uniform(-0.5, 0.5), 'y': rng.uniform(-0.5, 0.5), 'z': rng.uniform(0.05, 4.0),
         'roll': rng.uniform(-math.pi, math.pi), 'pitch': rng.uniform(-1.2, 1.2), 'yaw': rng.uniform(-math.pi, math.pi)}
    if angle_edge:
        r['roll'] = rng.choice([1, -1]) * rng.uniform(3.10, math.pi)
    return r


def rse2(rng):
    return dc.se2(rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-math.pi, math.pi))


def q(v):
    return [float(x) for x in v]


def build(seed=7):
    rng = random.Random(seed)
    g = {}
    g['camera_quat'] = [{'pitch': p, 'up': up, 'q': q(dc.camera_quat(p, up))}
                        for p in [0, 10, 36, 45.5, 80] for up in (True, False)]
    g['quat_to_rpy'] = []
    for _ in range(40):
        qq = dc.q_rpy(rng.uniform(-3, 3), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3))
        g['quat_to_rpy'].append({'q': q(qq), 'rpy': q(dc.quat_to_rpy(qq))})
    g['marker_in_base'] = []
    g['dock_error'] = []
    g['goal_from_marker'] = []
    for _ in range(60):
        cam = [rng.uniform(0, 0.3), 0.0, rng.uniform(0.3, 0.8)]
        pitch = rng.uniform(20, 50)
        cq = dc.camera_quat(pitch)
        a, b = rrec(rng), rrec(rng)
        pa, qa = dc.marker_in_base(a, cam, cq)
        g['marker_in_base'].append({'rec': a, 'cam': cam, 'pitch': pitch, 'p': q(pa), 'q': q(qa)})
        pb = dc.marker_in_base(b, cam, cq)
        g['dock_error'].append({'a': a, 'b': b, 'cam': cam, 'pitch': pitch, 'out': q(dc.dock_error((pa, qa), pb))})
        odom = rse2(rng)
        gm = dc.goal_from_marker(odom, a, b, cam, cq)
        s_mid = rng.uniform(0.1, 0.6)
        th = rng.uniform(-math.pi, math.pi)
        g['goal_from_marker'].append({'odom': q(odom), 'now': a, 'taught': b, 'cam': cam, 'pitch': pitch,
                                      'out': q(gm), 's_mid': s_mid, 'final': q(dc.final_from_mid(gm, s_mid)),
                                      'th': th, 'out_th': q(dc.goal_from_marker_th(odom, a, b, cam, cq, th))})
    g['se2'] = []
    for _ in range(60):
        a, b = rse2(rng), rse2(rng)
        g['se2'].append({'a': q(a), 'b': q(b), 'compose': q(dc.se2_compose(a, b)), 'inv': q(dc.se2_inv(a)),
                         'lane_offset': q(dc.lane_offset(a, b))})
    g['lane_cmd'] = []
    for _ in range(120):
        goal = rse2(rng)
        pose = dc.se2_compose(goal, dc.se2(rng.uniform(-0.8, 0.2), rng.uniform(-0.1, 0.1), rng.uniform(-0.3, 0.3)))
        v = rng.choice([0.03, -0.03, 0.06, 0.012, -0.05])
        steer = rng.choice([6.0, 3.0, 1.0])
        g['lane_cmd'].append({'pose': q(pose), 'goal': q(goal), 'v': v, 'steer': steer,
                              'out': q(dc.lane_cmd(pose, goal, v, steer_max_deg=steer))})
    g['ramp_speed'] = []
    for _ in range(150):
        v_prev = rng.choice([0.0, rng.uniform(-0.09, 0.09)])
        left = rng.choice([rng.uniform(-0.01, 0.02), rng.uniform(0.0, 0.8)])
        v_max = rng.choice([0.03, 0.05, 0.08, 0.01])
        dt = rng.choice([0.02, 0.05])
        g['ramp_speed'].append({'v_prev': v_prev, 'left': left, 'v_max': v_max, 'dt': dt,
                                'out': dc.ramp_speed(v_prev, left, v_max, dt)})
    g['ramp_speed_j'] = []
    for _ in range(150):
        v_prev = rng.choice([0.0, rng.uniform(0.0, 0.22)])
        a_prev = rng.choice([0.0, rng.uniform(-0.5, 0.3)])
        left = rng.choice([rng.uniform(-0.01, 0.03), rng.uniform(0.0, 0.8)])
        v_max = rng.choice([0.03, 0.075, 0.2])
        g['ramp_speed_j'].append({'v_prev': v_prev, 'a_prev': a_prev, 'left': left, 'v_max': v_max, 'dt': 0.02,
                                  'out': list(dc.ramp_speed_j(v_prev, a_prev, left, v_max, 0.02))})
    g['ramp_turn'] = []
    for _ in range(150):
        w_prev = rng.choice([0.0, rng.uniform(-0.35, 0.35)])
        err = rng.choice([rng.uniform(-0.05, 0.05), rng.uniform(-3.0, 3.0)])
        w_max = rng.choice([0.2, 0.3])
        g['ramp_turn'].append({'w_prev': w_prev, 'err': err, 'w_max': w_max, 'dt': 0.02,
                               'out': dc.ramp_turn(w_prev, err, w_max, 0.02)})
    g['rec_stats'] = []
    for _ in range(40):
        n = rng.randint(1, 31)
        edge = rng.random() < 0.5
        recs = [rrec(rng, angle_edge=edge) for _ in range(n)]
        st = dc.rec_stats(recs)
        g['rec_stats'].append({'recs': recs, 'out': {k: st[k] for k in KEYS},
                               'std': {k: st[k + '_std'] for k in KEYS}, 'n': st['n']})
    g['mid_check'] = []
    for _ in range(120):
        goal = rse2(rng)
        pose = dc.se2_compose(goal, dc.se2(rng.uniform(-0.03, 0.03), rng.uniform(-0.01, 0.01), math.radians(rng.uniform(-1.5, 1.5))))
        k, r, la, dt = dc.mid_check(pose, goal)
        g['mid_check'].append({'pose': q(pose), 'goal': q(goal), 'kind': k, 'out': [r, la, dt]})
    g['plan_teach'] = []
    for s in [0.05, 0.15, 0.199, 0.2, 0.35, 0.455, 1.0]:
        try:
            g['plan_teach'].append({'s_lost': s, 'ok': True, 'out': list(dc.plan_teach(s))})
        except ValueError:
            g['plan_teach'].append({'s_lost': s, 'ok': False})
    g['back_gate'] = []
    for _ in range(30):
        gate = dc.BackGate(max_back=rng.choice([0.5, 1.2]), lost_gap=rng.choice([0.25, 0.5]))
        t, s, det, ops = 0.0, 0.0, None, []
        for _ in range(rng.randint(5, 80)):
            t = round(t + rng.choice([0.02, 0.02, 0.07, 0.3, 0.6]), 3)
            s = round(s + rng.uniform(0, 0.03), 4)
            if rng.random() < 0.6:
                det = t
            st = gate.update(t, det, s)
            ops.append({'now': t, 'det': det, 's': s, 'out': st, 'last_s': gate.last_s, 'n': gate.n})
        g['back_gate'].append({'max_back': gate.max_back, 'lost_gap': gate.lost_gap, 'ops': ops})
    g['forward_gate'] = []
    for _ in range(30):
        gate = dc.ForwardGate(n_consec=rng.choice([3, 5]), max_dist=rng.choice([0.15, 0.8]), gap=0.25)
        t, d, det, ops = 0.0, 0.0, None, []
        for _ in range(rng.randint(5, 80)):
            t = round(t + rng.choice([0.02, 0.035, 0.07, 0.3]), 3)
            d = round(d + rng.uniform(0, 0.02), 4)
            if rng.random() < 0.5:
                det = t
            st = gate.update(t, det, d)
            ops.append({'now': t, 'det': det, 'd': d, 'out': st, 'run': gate.run})
        g['forward_gate'].append({'n': gate.n, 'max_dist': gate.max_dist, 'gap': gate.gap, 'ops': ops})
    g['scan'] = scan_cases(random.Random(seed + 1))
    return g


def scene(rng):
    """방 하나: 벽 3개 + 테이블 다리 4개 (세상 좌표 선분)."""
    segs = [((-1.5, 1.2), (2.0, 1.2)), ((2.0, 1.2), (2.0, -1.4)), ((-1.5, -1.4), (2.0, -1.4))]
    for cx, cy in [(0.35, 0.45), (0.35, -0.45), (1.15, 0.45), (1.15, -0.45)]:
        cx += rng.uniform(-0.05, 0.05)
        h = 0.02
        segs += [((cx - h, cy - h), (cx + h, cy - h)), ((cx + h, cy - h), (cx + h, cy + h)),
                 ((cx + h, cy + h), (cx - h, cy + h)), ((cx - h, cy + h), (cx - h, cy - h))]
    return segs


def scan_from(segs, pose, rng, noise=0.005, step_deg=0.5):
    """pose (세상) 에서 본 라이다 점 (로봇 좌표). 광선마다 가장 가까운 선분."""
    pts = []
    x0, y0, th = pose
    for k in range(int(360 / step_deg)):
        a = math.radians(k * step_deg)
        dx, dy = math.cos(th + a), math.sin(th + a)
        best = None
        for (ax, ay), (bx, by) in segs:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - x0) * ey - (ay - y0) * ex) / den
            u = ((ax - x0) * dy - (ay - y0) * dx) / den
            if t > 0.05 and 0 <= u <= 1 and (best is None or t < best):
                best = t
        if best is not None:
            rr = best + rng.gauss(0, noise)
            pts.append([round(rr * math.cos(a), 6), round(rr * math.sin(a), 6)])
    return pts


def scan_cases(rng):
    out = []
    for i in range(5):
        segs = scene(rng)
        ref = scan_from(segs, (0.0, 0.0, 0.0), rng) + scan_from(segs, (0.0, 0.0, 0.0), rng)   # 가르칠 때 여러 장
        cur_pose = (rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), math.radians(rng.uniform(-3, 3)))
        cur = scan_from(segs, cur_pose, rng)
        r = 2.0 if i % 2 == 0 else 0.8
        B, BC, NB = sm.prep(ref, r=r)
        res = sm.icp(cur, (B, BC, NB), r=r)
        out.append({'ref': ref, 'cur': cur, 'r': r, 'true': list(cur_pose),
                    'trim_cur': sm.trim(cur, r=r).tolist(), 'B': B.tolist(), 'BC': BC.tolist(), 'NB': NB.tolist(),
                    'icp': {k: res[k] for k in ('x', 'y', 'th', 'inlier', 'rms', 'n', 'ok') if k in res}})
    # 못 믿는 경우: 사람이 가림(겹침 부족)·점 모자람
    segs = scene(rng)
    ref = scan_from(segs, (0.0, 0.0, 0.0), rng)
    cur = [p for p in scan_from(segs, (0.01, 0.0, 0.0), rng) if p[1] > 0.3]
    res = sm.icp(cur, ref, r=2.0)
    out.append({'ref': ref, 'cur': cur, 'r': 2.0, 'true': [0.01, 0.0, 0.0], 'trim_cur': sm.trim(cur, r=2.0).tolist(),
                'icp': {k: res[k] for k in ('x', 'y', 'th', 'inlier', 'rms', 'n', 'ok') if k in res}})
    return out


def text():
    return json.dumps(build(), indent=None, separators=(',', ':')) + '\n'


if __name__ == '__main__':
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w') as f:
        f.write(text())
    print('정답 저장', OUT)
