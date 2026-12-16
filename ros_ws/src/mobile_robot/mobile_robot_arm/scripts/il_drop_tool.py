#!/usr/bin/env python3
"""녹화 데이터에서 한 공구의 에피소드만 빼기 (il_ros venv).

  python3 il_drop_tool.py --tool cutter

원본은 지우지 않고 ~/il_data/grasp_ros_backup_<시각> 으로 옮겨 둠 → 잘못 지워도 되돌릴 수 있음.
"""
import argparse
import os
import shutil
import sys
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tool', required=True, help='hammer / driver / cutter / axe')
    ap.add_argument('--root', default=os.path.expanduser('~/il_data'))
    a = ap.parse_args()

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.datasets.dataset_tools import delete_episodes

    src = os.path.join(a.root, 'grasp_ros')
    repo = 'local/gongubot_grasp_ros'
    ds = LeRobotDataset(repo, root=src)
    task = f'grasp the {a.tool}'
    tasks = ds.meta.episodes['tasks']
    drop = [i for i, t in enumerate(tasks) if task in t]
    print(f'전체 {ds.meta.total_episodes}개 중 {a.tool}: {len(drop)}개 (번호 {drop})')
    if not drop:
        sys.exit('뺄 것이 없습니다')
    if input('빼까요? [y/N] ').strip().lower() != 'y':
        sys.exit('그만둠')

    tmp = src + '_tmp'
    shutil.rmtree(tmp, ignore_errors=True)
    new = delete_episodes(ds, drop, output_dir=tmp, repo_id=repo)
    n = new.meta.total_episodes
    backup = f'{src}_backup_{time.strftime("%H%M%S")}'
    os.rename(src, backup)
    os.rename(tmp, src)
    print(f'완료: 남은 {n}개 → {src}\n원본 보관: {backup} (확인 후 지워도 됨)')


if __name__ == '__main__':
    main()
