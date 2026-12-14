"""ACT 잡기 루프 파이썬 ↔ C++ 비교용 정답 만들기 (12-10, C++ 전환 ②).

파이썬 il_grasp.grasp 가 '정답'. 가짜 시계·팔·정책으로 여러 상황(깊이 자르기·너무 깊음·너무 멂·시간 초과·멈춰·쥠·배속)을 돌려
틱마다 보낸 자세·그리퍼와 끝난 이유를 mobile_robot_policy_executor/test/grasp_golden.json 에 적는다.
C++ gtest(test_grasp_core)는 같은 틱 시각에 같은 정책 동작(길이 1 묶음)을 넣어 같은 값을 내는지 본다. 파이썬을 바꾸면:
  python3 tests/grasp_golden.py        (다시 만들기)  → pytest 가 파일과 같은지 확인
"""
import json
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('mobile_robot_arm', 'mobile_robot_arm/scripts'):
    sys.path.insert(0, os.path.join(ROOT, p))

import il_grasp as G  # noqa: E402
from mobile_robot_arm import il_core as c  # noqa: E402

OUT = os.path.join(ROOT, 'mobile_robot_policy_executor', 'test', 'grasp_golden.json')
P3 = {'joint1': 0.0, 'joint2': -0.5, 'joint3': 0.5, 'joint4': 0.5, 'joint5': 0.0}
P4 = {'joint1': 0.0, 'joint2': -0.3, 'joint3': 0.3, 'joint4': 0.6, 'joint5': 0.0}
END = {'ok': 'held', 'stopped': 'stopped', 'stopped_holding': 'stopped',
       'too_deep': 'too_deep', 'too_far': 'too_far', 'timeout': 'timeout'}


class Arm:
    def __init__(self, q):
        self.q = dict(q, gripper_joint_1=c.GRIP_OPEN)
        self.ticks = []

    def follower(self):
        return dict(self.q)

    def stream(self, q, grip, dt):
        self.ticks.append([round(q[m], 12) for m in c.ARM] + [grip])
        self.q.update({m: q[m] for m in c.ARM})

    def hold_here(self, grip=None):
        pass

    def go(self, q, grip, **k):
        self.q.update({m: q[m] for m in c.ARM})


class Clock:
    def __init__(self):
        self.t = 0.0
        self.times = [0.0]

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.001)
        self.times.append(self.t)


class Cams:
    def read(self):
        return {'top': 0, 'wrist': 0}


def scenario(rng):
    kind = rng.choice(['ok', 'ok', 'deep', 'too_deep', 'far', 'timeout', 'stop', 'walk'])
    speed = rng.choice([0.5, 0.8, 1.0, 1.2, 1.5, 2.0])          # 2.0 = 범위 밖 → 1.5 로 잘림
    deep = rng.choice([1.0, 1.2, 1.4])
    start = {m: P3[m] + rng.uniform(-0.03, 0.03) for m in c.ARM}
    close_after = rng.randint(2, 40) if kind != 'timeout' else 10 ** 9
    flicker = rng.random() < 0.4                                  # 닫기·열기를 섞어 냄 (연달아 세기 확인)
    stop_at = rng.uniform(0.3, 3.0) if kind == 'stop' else 1e9
    run_max = rng.uniform(1.0, 3.0) if kind == 'timeout' else 20.0
    depth_goal = {'ok': 0.8, 'deep': deep + 0.15, 'too_deep': deep + 0.6, 'far': 0.3, 'timeout': 0.5,
                  'stop': 0.9, 'walk': 0.7}[kind]
    tgt = {m: P3[m] + depth_goal * (P4[m] - P3[m]) for m in c.ARM}
    if kind == 'far':
        tgt['joint1'] = P3['joint1'] + rng.choice([-1, 1]) * (G.FAR + 0.2)
    n = {'k': 0}
    acts = []

    def infer(obs):
        n['k'] += 1
        k = n['k']
        a = {m: tgt[m] + (rng.gauss(0, 0.02) if kind == 'walk' else 0.0) for m in c.ARM}
        frac = min(1.0, k / rng.choice([5, 10, 20]))
        a = {m: start[m] + frac * (a[m] - start[m]) for m in c.ARM}
        close = k > close_after and not (flicker and rng.random() < 0.3)
        g = c.GRIP_FIRM if close else c.GRIP_OPEN
        g += rng.uniform(-0.05, 0.05)
        act = [a[m] for m in c.ARM] + [g]
        acts.append([round(x, 12) for x in act])
        acts[-1] = [round(x, 12) for x in act]
        return acts[-1]
    clk, arm = Clock(), Arm(start)
    stop = (lambda: '멈춰' if clk.t >= stop_at else '')
    reason, q, _ = G.grasp(arm, Cams(), infer, P3, P4, deep, stop, run_max=run_max, now=clk.now, sleep=clk.sleep,
                           speed=speed, start=dict(start))
    return {
        'kind': kind, 'speed': speed, 'deep': deep, 'run_max': run_max, 'stop_at': stop_at if stop_at < 1e8 else -1,
        'start': [start[m] for m in c.ARM], 'actions': acts, 'tick_times': clk.times,
        'ticks': arm.ticks, 'end': END[reason],
        'q_grasp': [q[m] for m in c.ARM] if q else None,
    }


def build():
    rng = random.Random(20261210)
    return {
        'p3': [P3[m] for m in c.ARM], 'p4': [P4[m] for m in c.ARM],
        'deep_stop': G.DEEP_STOP, 'far': G.FAR, 'grip_open': c.GRIP_OPEN, 'grip_firm': c.GRIP_FIRM,
        'latch_n': G.LATCH_N, 'after_grip': G.AFTER_GRIP, 'step': c.STEP, 'sub': c.SUB, 'fps': c.FPS,
        'scenarios': [scenario(rng) for _ in range(300)],
    }


def dump(d):
    return json.dumps(d, separators=(',', ':'))


if __name__ == '__main__':
    with open(OUT, 'w') as f:
        f.write(dump(build()))
    d = json.load(open(OUT))
    from collections import Counter
    print(OUT, os.path.getsize(OUT), Counter(s['end'] for s in d['scenarios']), sum(len(s['ticks']) for s in d['scenarios']))
