#!/usr/bin/env python3
"""녹화 시연에서 팔이 칸 안으로 얼마나 깊이 내려갔나 → '너무 깊음(DEEP)' 기준이 맞는지 (il_ros venv, 노트북). 데이터는 안 바꿈.

  python3 il_check_depth.py            # 칸마다 에피소드별 가장 깊이, 지금 기준과 비교

깊이 = il_core.depth: 칸 위(p3) 0, 경로 4번 점 1 (3→4 방향으로 얼마나 내려갔나). 정책 실행 때는 보낼 목표가
기준(R_DEEP, 2번 칸 1.4)을 넘으면 too_deep 으로 멈춤 (D44: 시연보다 기준이 빡빡한지 보려고).
상태(실제 자세)와 동작(리더 팔 목표) 둘 다 봄: 정책이 내는 건 동작 쪽.
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import il_record_ros as R  # noqa: E402

from mobile_robot_arm import arm_core as core  # noqa: E402
from mobile_robot_arm import il_core as c  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=os.path.expanduser('~/il_data/grasp_ros'))
    a = ap.parse_args()
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ds = LeRobotDataset('local/gongubot_grasp_ros', root=a.root)
    d = core.load()
    pts = {s: R.slot_path(d, s) for s in (1, 2)}
    eps = ds.meta.episodes
    cols = ds.hf_dataset.with_format('numpy')
    state, action = np.asarray(cols['observation.state']), np.asarray(cols['action'])
    idx = {m: k for k, m in enumerate(c.NAMES)}

    def dep(row, s):
        q = {m: float(row[idx[m]]) for m in c.ARM}
        return c.depth(q, pts[s][2], pts[s][3])

    res = {1: [], 2: []}
    for i in range(ds.meta.total_episodes):
        f, t = int(eps['dataset_from_index'][i]), int(eps['dataset_to_index'][i])
        q0 = {m: float(state[f][idx[m]]) for m in c.ARM}
        s = min((1, 2), key=lambda s: max(abs(q0[m] - pts[s][2][m]) for m in c.ARM))
        res[s].append((i, max(dep(r, s) for r in state[f:t]), max(dep(r, s) for r in action[f:t])))
    for s in (1, 2):
        if not res[s]:
            continue
        st = sorted(x[1] for x in res[s])
        ac = sorted(x[2] for x in res[s])
        lim = R.R_DEEP.get(s, 1.4)
        pct = lambda v, p: v[min(len(v) - 1, int(len(v) * p))]
        print(f'{s}번 칸 ({len(res[s])}개 시연, 지금 기준 {lim}):')
        print(f'  실제 자세 가장 깊이: 가운데 {pct(st, 0.5):.2f} · 95% {pct(st, 0.95):.2f} · 최대 {st[-1]:.2f}')
        print(f'  리더 목표 가장 깊이: 가운데 {pct(ac, 0.5):.2f} · 95% {pct(ac, 0.95):.2f} · 최대 {ac[-1]:.2f}')
        over = [(i, round(x, 2)) for i, _, x in res[s] if x > lim]
        print(f'  기준 넘은 시연: {len(over)}개 {over[:10]}')


if __name__ == '__main__':
    main()
