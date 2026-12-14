#!/usr/bin/env python3
"""녹화 데이터의 에피소드마다 몇 번 칸인지 확인 (il_ros venv, 노트북). 데이터는 바꾸지 않음.

  python3 il_check_slots.py

녹화는 칸 위(p3)에서 클러치로 정확히 시작(D34) → 첫 프레임 자세가 가장 가까운 칸 = 그 에피소드의 칸.
칸별로 따로 학습할 때(D39) 에피소드 범위(예: 75-149)가 정말 한 칸인지 먼저 본다.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import il_record_ros as R  # noqa: E402

from mobile_robot_arm import arm_core as core  # noqa: E402
from mobile_robot_arm import il_core as c  # noqa: E402


def ranges(nums):
    """[0,1,2,5,6] → '0-2, 5-6'"""
    out, start, prev = [], None, None
    for n in nums:
        if start is None:
            start = prev = n
        elif n == prev + 1:
            prev = n
        else:
            out.append(f'{start}-{prev}' if start != prev else f'{start}')
            start = prev = n
    if start is not None:
        out.append(f'{start}-{prev}' if start != prev else f'{start}')
    return ', '.join(out) or '(없음)'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=os.path.expanduser('~/il_data/grasp_ros'))
    a = ap.parse_args()

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ds = LeRobotDataset('local/gongubot_grasp_ros', root=a.root)
    d = core.load()
    p3 = {s: R.slot_path(d, s)[2] for s in (1, 2)}

    eps = ds.meta.episodes
    by_slot, unsure = {1: [], 2: []}, []
    for i in range(ds.meta.total_episodes):
        st = ds.hf_dataset[int(eps['dataset_from_index'][i])]['observation.state']
        q = {m: float(st[k]) for k, m in enumerate(c.NAMES) if m in c.ARM}
        dist = {s: max(abs(q[m] - p3[s][m]) for m in c.ARM) for s in (1, 2)}
        near = min(dist, key=dist.get)
        if dist[near] > 0.05:                 # 약 3° 넘게 떨어지면 어느 칸인지 확실하지 않음
            unsure.append((i, dist))
        by_slot[near].append(i)

    print(f'전체 {ds.meta.total_episodes}개')
    for s in (1, 2):
        print(f'  {s}번 칸: {len(by_slot[s])}개  번호 {ranges(by_slot[s])}')
    for i, dist in unsure:
        print(f'  ⚠ {i}번: 두 칸 모두에서 멂 (1번 {dist[1]:.3f}, 2번 {dist[2]:.3f} rad)')
    if not unsure:
        print('  모두 칸 위(p3)에서 시작함 ✅')


if __name__ == '__main__':
    main()
