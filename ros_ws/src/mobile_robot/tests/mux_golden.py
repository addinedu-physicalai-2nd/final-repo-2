"""바퀴 중재 파이썬 ↔ C++ 비교용 정답 만들기 (12-10, C++ 전환 ①).

파이썬 mux_core 가 '정답'. 실제 설정(config/twist_mux.yaml)으로 임의 순서의 입력·잠금·시간을 많이 만들어
select()·Brake·blocked_text·arm_locks 결과를 mobile_robot_safety/test/mux_golden.json 에 적는다.
C++ gtest(test_mux_core)는 같은 파일을 읽어 결과가 같은지 본다. 파이썬을 바꾸면:
  python3 tests/mux_golden.py        (다시 만들기)  → pytest 가 파일과 같은지 확인
"""
import json
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'mobile_robot_safety'))

import yaml  # noqa: E402

from mobile_robot_safety.mux_core import Brake, Mux, arm_locks, blocked_text, load_config  # noqa: E402

CFG = os.path.join(ROOT, 'mobile_robot_safety', 'config', 'twist_mux.yaml')
OUT = os.path.join(ROOT, 'mobile_robot_safety', 'test', 'mux_golden.json')
STATES = ['idle', 'moving_support', 'moving_done', 'moving_run', 'moving_policy', 'tracking', 'supporting',
          'holding', 'stopped', 'error', 'offline', '', 'unknown_state']


def scenario_random(src, locks, rng, steps):
    """아무 순서: 입력·잠금이 띄엄띄엄 → 만료·잠금 끊김(=잠김) 경우가 많음."""
    m, brake = Mux(src, locks), Brake()
    names, lock_names = [s.name for s in src], [lk.name for lk in locks]
    t, ops = 0.0, []
    for _ in range(steps):
        t = round(t + rng.choice([0.01, 0.05, 0.05, 0.1, 0.2, 0.3, 0.6]), 3)
        kind = rng.random()
        if kind < 0.45:
            n = rng.choice(names)
            m.feed(n, t)
            ops.append({'op': 'feed', 't': t, 'name': n})
        elif kind < 0.75:
            n, on = rng.choice(lock_names), rng.random() < 0.3
            m.set_lock(n, on, t)
            ops.append({'op': 'lock', 't': t, 'name': n, 'on': on})
        ops.append(select(m, brake, t, names, rng))
    return ops


def scenario_live(src, locks, rng, steps):
    """실제처럼: wheel_guard 가 20 Hz 로 잠금 셋을 계속 보내고, 입력 한두 개가 꾸준히 옴. 잠금은 가끔 바뀜."""
    m, brake = Mux(src, locks), Brake()
    names, lock_names = [s.name for s in src if s.name != 'brake'], [lk.name for lk in locks]
    state = {n: False for n in lock_names}
    feeding = set(rng.sample(names, 2))
    t, ops = 0.0, []
    for i in range(steps):
        t = round(t + 0.05, 3)
        if rng.random() < 0.08:
            n = rng.choice(lock_names)
            state[n] = not state[n]
        if rng.random() < 0.05:
            feeding = set(rng.sample(names, rng.choice([1, 2])))
        for n in lock_names:
            m.set_lock(n, state[n], t)
            ops.append({'op': 'lock', 't': t, 'name': n, 'on': state[n]})
        for n in sorted(feeding):
            m.feed(n, t)
            ops.append({'op': 'feed', 't': t, 'name': n})
        if rng.random() < 0.1:                                       # 브레이크 입력도 가끔 (wheel_guard 가 보낸 것처럼)
            m.feed('brake', t)
            ops.append({'op': 'feed', 't': t, 'name': 'brake'})
        ops.append(select(m, brake, t, names, rng))
    return ops


def select(m, brake, t, names, rng):
    moving = sorted(n for n in names if rng.random() < 0.6)
    active, reason, blocked = m.select(t)
    b = brake.step(t, active, blocked)
    return {'op': 'select', 't': t, 'active': active or '', 'reason': reason, 'blocked': blocked,
            'brake': b, 'moving': moving, 'text': blocked_text(reason, set(moving)), 'text_all': blocked_text(reason)}


def make(seed=1210):
    def fresh():                                     # 시나리오마다 새로 (Mux 가 Entry 를 고쳐 쓰므로 같이 쓰면 시각이 새어 나감)
        with open(CFG) as f:
            return load_config(yaml.safe_load(f))[:2]
    src, locks = fresh()
    rng = random.Random(seed)
    scenarios = [scenario_random(*fresh(), rng, 600), scenario_live(*fresh(), rng, 1500)]
    arms = [{'state': s, 'fresh': fr, 'use_arm': ua, 'locks': list(arm_locks(s, fr, ua))}
            for s in STATES for fr in (True, False) for ua in (True, False)]
    cfg = {'sources': [[e.name, e.priority, e.timeout, e.topic] for e in src],
           'locks': [[e.name, e.priority, e.timeout, e.topic] for e in locks]}
    return {'config': cfg, 'scenarios': scenarios, 'arm_locks': arms}


if __name__ == '__main__':
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w', encoding='utf-8') as f:
        json.dump(make(), f, ensure_ascii=False, separators=(',', ':'))
    print(f'정답 {OUT}')
