#!/usr/bin/env python3
"""모방학습 데이터·모델을 허깅페이스 Hub 에 올리기 (12-10, LeRobot 기본 방식). 로봇·ROS 필요 없음, 팔 안 움직임.

먼저 한 번: hf auth login   (쓰기 권한 토큰, 노트북·서버 각각)

  # 녹화 데이터 → leeswallow/gongubot_grasp (공개). LeRobot 이 버전 태그(v3.0)를 붙임 → lerobot-train 이 이름으로 받을 수 있음
  python3 il_hub.py dataset ~/il_data/grasp_ros leeswallow/gongubot_grasp

  # 학습된 모델 (체크포인트 폴더) → leeswallow/act_grasp_slot1. config·가중치·정규화·train_config.json 그대로
  python3 il_hub.py model ~/il_models/act_grasp_slot1/060000 leeswallow/act_grasp_slot1 --note "1번 칸, 에피소드 75~149"

  python3 il_hub.py dataset ... --private      # 비공개로 올릴 때
올린 뒤 쓰기: 정책 노드 --slot1 leeswallow/act_grasp_slot1 (처음 한 번 받으면 캐시, 시연은 HF_HUB_OFFLINE=1)
"""
import argparse
import json
import os
import sys

TAGS = ['lerobot', 'act', 'omx', 'gongubot', 'mobile-manipulator']


def push_dataset(root, repo, private):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    root = os.path.expanduser(root)
    if not os.path.isfile(os.path.join(root, 'meta', 'info.json')):
        sys.exit(f'LeRobot 데이터 폴더가 아님 (meta/info.json 없음): {root}')
    ds = LeRobotDataset(repo, root=root)                     # 로컬 폴더를 Hub 이름으로 열기 (내용은 그대로)
    print(f'📦 데이터: {ds.num_episodes}개 에피소드, {ds.num_frames}프레임 → {repo} ({"비공개" if private else "공개"})')
    ds.push_to_hub(tags=TAGS, private=private)               # images/ 는 빼고 videos·data·meta, 버전 태그까지 (LeRobot 0.4.4)
    print(f'✅ 올림: https://huggingface.co/datasets/{repo}')


def model_card(cfg, note):
    d = cfg.get('dataset', {})
    eps = d.get('episodes')
    eps_txt = f'{len(eps)}개 ({eps[0]}~{eps[-1]})' if eps else '전체'
    return f"""---
library_name: lerobot
tags: [{', '.join(TAGS)}]
---
# {cfg.get('job_name', 'act_grasp')}

공구봇 모바일 매니퓰레이터 (OMX 팔) — 칸에 놓인 공구를 **잡는 동작만** 배운 ACT 정책. 칸 위까지·들기·건네기는 좌표 경로.
{note}

- 데이터: `{d.get('repo_id')}` — 에피소드 {eps_txt}
- 학습: {cfg.get('steps')} 스텝, chunk {cfg.get('policy', {}).get('chunk_size')} / n_action_steps {cfg.get('policy', {}).get('n_action_steps')}
- 코드: https://github.com/JunYeoby/gongubot_mobile_robot (`mobile_robot_arm/scripts/il_policy_node.py`)
"""


def push_model(path, repo, private, note):
    from huggingface_hub import HfApi
    path = os.path.expanduser(path)
    pm = os.path.join(path, 'pretrained_model')
    if os.path.isdir(pm):
        path = pm
    need = ['config.json', 'model.safetensors']
    miss = [f for f in need if not os.path.isfile(os.path.join(path, f))]
    if miss:
        sys.exit(f'모델 폴더가 아님 ({", ".join(miss)} 없음): {path}')
    cfg = {}
    tc = os.path.join(path, 'train_config.json')
    if os.path.isfile(tc):
        cfg = json.load(open(tc))
    api = HfApi()
    api.create_repo(repo, repo_type='model', private=private, exist_ok=True)
    api.upload_folder(repo_id=repo, folder_path=path, repo_type='model',
                      commit_message=f'upload {os.path.basename(os.path.dirname(path)) or path}')
    api.upload_file(path_or_fileobj=model_card(cfg, note).encode(), path_in_repo='README.md', repo_id=repo,
                    repo_type='model', commit_message='model card')
    print(f'✅ 올림: https://huggingface.co/{repo}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('kind', choices=['dataset', 'model'])
    ap.add_argument('path', help='로컬 데이터 폴더 또는 체크포인트 폴더')
    ap.add_argument('repo', help='Hub 이름 (예: leeswallow/gongubot_grasp)')
    ap.add_argument('--private', action='store_true', help='비공개로 (기본 공개)')
    ap.add_argument('--note', default='', help='모델 카드에 한 줄 (예: 1번 칸, 에피소드 75~149)')
    a = ap.parse_args()
    if a.repo.count('/') != 1:
        sys.exit(f'Hub 이름은 "아이디/이름" 모양: {a.repo}')
    if a.kind == 'dataset':
        push_dataset(a.path, a.repo, a.private)
    else:
        push_model(a.path, a.repo, a.private, a.note)


if __name__ == '__main__':
    main()
