"""이리 와 다가가기 파이썬 ↔ C++ 비교용 정답 (12-10, C++ 전환 ③).

파이썬 geometry.py (라이다 점·사람 찾기·앞 통로) 와 smooth.py (SmoothFollower) 가 정답.
임의 라이다 장면 400개 + 다가가기 시나리오 200개 (놓침·라이다 끊김·막힘·도착·다시 출발·정지 거리 바뀜) →
mobile_robot_approach/test/approach_golden.json. C++ gtest(test_approach_core) 가 같은 입력으로 같은 값을 내는지 본다.
  python3 tests/approach_golden.py        (파이썬을 바꾸면 다시 만들기)
"""
import json
import math
import os
import random
import struct
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('mobile_robot_common', 'mobile_robot_approach'):
    sys.path.insert(0, os.path.join(ROOT, p))

from mobile_robot_common.geometry import find_person, front_clearance, scan_to_points  # noqa: E402
from mobile_robot_approach.smooth import SmoothFollower  # noqa: E402

OUT = os.path.join(ROOT, 'mobile_robot_approach', 'test', 'approach_golden.json')
F32 = lambda x: struct.unpack('f', struct.pack('f', x))[0]   # noqa: E731  LaserScan 은 float32


def scene(rng):
    n = rng.choice([360, 720])
    amin, inc = -math.pi, 2 * math.pi / n
    px, py = rng.uniform(0.3, 3.5), rng.uniform(-1.2, 1.2)        # 사람 (다리 두 개)
    legs = [(px, py - 0.1), (px, py + 0.1)]
    if rng.random() < 0.5:                                          # 앞 통로 물체 (반쯤만)
        legs.append((rng.uniform(0.4, 1.0), rng.uniform(-0.4, 0.4)))
    wall = (3.0, 6.0) if rng.random() < 0.6 else (4.2, 6.0)          # 넓은 방: 사람 방향이 틀리면 못 찾음
    ranges = []
    for i in range(n):
        a = amin + inc * i
        r = rng.uniform(*wall)                                      # 벽
        for lx, ly in legs:
            d = math.hypot(lx, ly)
            if abs(math.atan2(math.sin(a - math.atan2(ly, lx)), math.cos(a - math.atan2(ly, lx)))) < 0.06 / d:
                r = min(r, d + rng.gauss(0, 0.01))
        u = rng.random()
        if u < 0.03:
            r = float('inf')
        elif u < 0.05:
            r = float('nan')
        elif u < 0.07:
            r = 0.01                                                # range_min 아래
        ranges.append(F32(r))
    tf = (rng.uniform(-0.1, 0.2), rng.uniform(-0.05, 0.05), rng.choice([0.0, math.pi, rng.uniform(-0.2, 0.2)]))
    cam = (rng.choice([0.25, -0.25, 0.0]), 0.0)
    ray = math.atan2(py - cam[1], px - cam[0]) + rng.gauss(0, 0.05) + (rng.choice([0, 0, 0, 1.5, 3.0]))
    pts = scan_to_points(ranges, amin, inc, 0.05, 12.0, tf)
    person = find_person(pts, cam, ray)
    clear = front_clearance(pts, exclude=person)
    clear0 = front_clearance(pts)
    enc = lambda v: None if v is None else v                        # noqa: E731
    return {'ranges': [None if not math.isfinite(r) else r for r in ranges],
            'nonfinite': [('inf' if math.isinf(r) else 'nan') if not math.isfinite(r) else '' for r in ranges],
            'amin': amin, 'inc': inc, 'tf': list(tf), 'cam': list(cam), 'ray': ray, 'n_pts': len(pts),
            'person': list(person) if person else None, 'clear': enc(clear if math.isfinite(clear) else None),
            'clear0': clear0 if math.isfinite(clear0) else None}


def follow(rng):
    kw = dict(stop_dist=rng.uniform(0.45, 0.8), restart_margin=0.15, slow_dist=1.0, max_lin=0.15, min_lin=0.05,
              max_ang=0.4, k_ang=1.2, deadband_deg=4.0, full_stop_heading_deg=45.0, tau_dist=0.25, tau_heading=0.3,
              hold=0.8, lin_acc=0.25, lin_dec=0.5, ang_acc=1.0, ang_dec=2.0,
              block_dist=rng.choice([None, 0.25]))
    sf = SmoothFollower(**kw)
    dist, head, dt, t = rng.uniform(0.5, 3.0), rng.uniform(-1.2, 1.2), 0.05, 0.0
    steps = []
    for k in range(rng.randint(40, 200)):
        t += dt
        dist = round(max(0.2, dist - 0.006 + rng.gauss(0, 0.01) + (0.4 if rng.random() < 0.01 else 0)), 5)
        head = round(head * 0.97 + rng.gauss(0, 0.03), 5)
        u = rng.random()
        d = dist if u > 0.15 else None                              # 라이다로 못 잼
        h = head if u > 0.07 else None                              # 사람도 놓침
        if rng.random() < 0.05:                                     # 길게 놓침
            d = h = None
        clear = rng.choice([math.inf] * 8 + [round(rng.uniform(0.0, 0.6), 4)])
        op = {'t': t, 'd': d, 'h': h, 'clear': clear if math.isfinite(clear) else None}
        if rng.random() < 0.01:
            sf.reset()
            op['reset'] = True
        if rng.random() < 0.01:
            sf.stop_dist = rng.uniform(0.45, 1.0)
            op['stop_dist'] = sf.stop_dist
        lin, ang, st = sf.step(t, dt, dist=d, heading=h, clear=clear)
        op.update(lin=lin, ang=ang, state=st)
        steps.append(op)
    kw['block_dist'] = -1 if kw['block_dist'] is None else kw['block_dist']
    return {'params': kw, 'dt': dt, 'steps': steps}


def build():
    rng = random.Random(20261210)
    return {'scenes': [scene(rng) for _ in range(120)], 'follows': [follow(rng) for _ in range(100)]}


def dump(d):
    return json.dumps(d, separators=(',', ':'), ensure_ascii=False)


if __name__ == '__main__':
    d = build()
    with open(OUT, 'w', encoding='utf-8') as f:
        f.write(dump(d))
    from collections import Counter
    sc = d['scenes']
    print(OUT, os.path.getsize(OUT), 'person found', sum(s['person'] is not None for s in sc), '/', len(sc),
          'clear finite', sum(s['clear'] is not None for s in sc),
          Counter(o['state'].split()[0] for f in d['follows'] for o in f['steps']))
