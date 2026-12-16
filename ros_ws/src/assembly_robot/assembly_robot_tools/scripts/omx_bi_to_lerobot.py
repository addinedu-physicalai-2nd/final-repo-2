#!/usr/bin/env python3
"""omx_bi_record.py 가 저장한 episodes/ 를 LeRobot 데이터셋으로 변환 (lerobot 이 깔린 venv 에서 실행)

  conda activate lerobot   (또는 lerobot venv)
  python omx_bi_to_lerobot.py --only-success                  # episodes → nuntasha/omx_bi_insert (로컬에만)
  python omx_bi_to_lerobot.py --only-success --push           # + Hugging Face 업로드
  python omx_bi_to_lerobot.py --preset place --only-success   # episodes_place → nuntasha/omx_place
  python omx_bi_to_lerobot.py --preset place_tgt --only-success --push   # + 목표 칸 원-핫 → nuntasha/omx_place_tgt
  python omx_bi_to_lerobot.py --preset place_tgt --src episodes_place_v4 --repo-id nuntasha/omx_place_v4 --only-success --push
      (--place-near 로 찍은 근접 에피소드: 무작위 배치라 '첫 빈 칸' 검사 없이 전부 사용)
  python omx_bi_to_lerobot.py --src episodes --repo-id local/omx_bi_insert --only-success   # 실패 표시는 빼기
  python omx_bi_to_lerobot.py --src episodes --repo-id <HF사용자명>/omx_bi_insert --only-success --push   # Hub 에 올리기
      (먼저 lerobot venv 에서 huggingface-cli login)

특징 (features)
  observation.state  (12,) float32  왼팔 joint1~5,그리퍼 + 오른팔 joint1~5,그리퍼 (팔로워 측정값, 로봇 원래 rad)
  action             (12,) float32  같은 순서의 리더 명령
  observation.images.{top,left_wrist,right_wrist}  video (480,640,3)
LeRobot 0.4 이상(데이터셋 v3: add_frame 에 task 포함, finalize 필요) 기준. 옛 버전이면 자동으로 다른 호출 방식을 시도.
"""
import argparse
import json
import os
import sys

import numpy as np


def import_dataset():
    for mod in ('lerobot.datasets.lerobot_dataset', 'lerobot.datasets', 'lerobot.common.datasets.lerobot_dataset'):
        try:
            m = __import__(mod, fromlist=['LeRobotDataset'])
            return m.LeRobotDataset
        except (ImportError, AttributeError):
            continue
    sys.exit('lerobot 을 import 할 수 없음 (lerobot venv 에서 실행했는지 확인)')


def read_video(path):
    import cv2
    cap = cv2.VideoCapture(path)
    frames = []
    while True:
        ok, f = cap.read()
        if not ok:
            break
        frames.append(cv2.cvtColor(f, cv2.COLOR_BGR2RGB))
    cap.release()
    return frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--preset', choices=['insert', 'place', 'place_tgt'], default='insert',
                    help='insert: episodes → nuntasha/omx_bi_insert (탑캠 결합 구역만) / '
                         'place: episodes_place → nuntasha/omx_place (탑캠 안 자름) / '
                         'place_tgt: place + 목표 칸 원-핫 5개를 observation.state 뒤에 붙임 → nuntasha/omx_place_tgt')
    ap.add_argument('--src', default=None)
    ap.add_argument('--repo-id', default=None)
    ap.add_argument('--root', default=None, help='저장 위치 (기본: LeRobot 기본 캐시)')
    ap.add_argument('--only-success', action='store_true')
    ap.add_argument('--robot-type', default='bi_omx')
    ap.add_argument('--crop-top', type=int, nargs=4, default=None, metavar=('X', 'Y', 'W', 'H'),
                    help='탑캠에서 M 주변만 잘라 쓰기 (기본: 결합 구역, 트레이 3개 제외). 0 0 0 0 이면 안 자름')
    ap.add_argument('--resize-wrist', type=int, nargs=2, default=[320, 240], metavar=('W', 'H'),
                    help='손목캠 해상도 줄이기 (기본 320x240, 학습 속도용). 0 0 이면 원본')
    ap.add_argument('--order', type=int, nargs='+', default=[1, 2, 3, 4, 5],
                    help='place: 녹화 때 쓴 채우는 순서 (예전 에피소드 검사용)')
    ap.add_argument('--drop-cams', nargs='*', default=None,
                    help='뺄 카메라 이름 (예: --drop-cams left_wrist). place 프리셋은 기본으로 left_wrist 를 뺌')
    ap.add_argument('--push', action='store_true', help='변환 후 Hugging Face Hub 에 올리기 (repo-id 는 사용자명/이름)')
    ap.add_argument('--private', action='store_true', help='--push 할 때 비공개 저장소로')
    a = ap.parse_args()
    P = {'insert': ('episodes', 'nuntasha/omx_bi_insert', [120, 50, 420, 225]),
         'place': ('episodes_place', 'nuntasha/omx_place', [0, 0, 0, 0]),
         'place_tgt': ('episodes_place', 'nuntasha/omx_place_tgt', [0, 0, 0, 0])}[a.preset]
    onehot = a.preset == 'place_tgt'
    is_place = a.preset in ('place', 'place_tgt')
    if a.drop_cams is None:
        a.drop_cams = ['left_wrist'] if is_place else []     # 오른팔만 쓰는 place 는 왼손 화면이 노이즈 (추론 때 왼팔 위치가 다름)
    a.src = a.src or P[0]
    a.repo_id = a.repo_id or P[1]
    a.crop_top = a.crop_top if a.crop_top is not None else P[2]
    print(f'{a.src} → {a.repo_id}' + (f' (root {a.root})' if a.root else ''))

    eps = sorted(d for d in os.listdir(a.src) if d.startswith('episode_') and os.path.exists(os.path.join(a.src, d, 'data.npz')))
    metas = [json.load(open(os.path.join(a.src, d, 'meta.json'))) for d in eps]
    if a.only_success:
        eps, metas = zip(*[(d, m) for d, m in zip(eps, metas) if m.get('success')]) if any(m.get('success') for m in metas) else ([], [])
    if is_place:                                             # 목표가 '순서상 첫 번째 빈 칸' 이 아닌 예전 무작위 에피소드는 뺌
        keep = []
        for d, m in zip(eps, metas):
            order = m.get('order', a.order)
            empty = [s for s in order if s not in m.get('filled_slots', [])]
            if m.get('layout') == 'near':                    # 근접 방식: 배치가 일부러 무작위 (목표는 IK 가 정함) → 검사 안 함
                keep.append((d, m))
                continue
            if 'target_slot' in m and empty and m['target_slot'] != empty[0]:
                print(f'  (뺌) {d}: 목표 칸 {m["target_slot"]} ≠ 첫 빈 칸 {empty[0]} (규칙이 다른 예전 무작위 배치)')
                continue
            keep.append((d, m))
        eps, metas = (zip(*keep) if keep else ([], []))
        eps, metas = list(eps), list(metas)
    if onehot:
        miss = [d for d, m in zip(eps, metas) if m.get('target_slot') not in (1, 2, 3, 4, 5)]
        if miss:
            print(f'  (뺌) 목표 칸 기록 없음: {miss}')
            eps, metas = zip(*[(d, m) for d, m in zip(eps, metas) if d not in miss])
            eps, metas = list(eps), list(metas)
        from collections import Counter
        print('목표 칸별 에피소드: ' + '  '.join(f'{k}:{v}' for k, v in sorted(Counter(m['target_slot'] for m in metas).items())))
    if not eps:
        sys.exit('변환할 에피소드가 없음')
    m0 = metas[0]
    fps, cams, names = m0['fps'], m0['cameras'], m0['state_names']
    if a.drop_cams:                                         # 정책 입력에서 뺄 카메라 (예: place 에 안 쓰는 왼손 손목캠)
        cams = [c for c in cams if c not in a.drop_cams]
    print(f'카메라: {cams}')
    h, w = 480, 640
    s_names = list(names) + ([f'target_slot_{k}' for k in range(1, 6)] if onehot else [])
    features = {
        'observation.state': {'dtype': 'float32', 'shape': (len(s_names),), 'names': s_names},
        'action': {'dtype': 'float32', 'shape': (len(names),), 'names': names},
    }
    crop = a.crop_top if a.crop_top and a.crop_top[2] > 0 else None
    rw = a.resize_wrist if a.resize_wrist and a.resize_wrist[0] > 0 else None
    for c in cams:
        hh, ww = (crop[3], crop[2]) if (c == 'top' and crop) else (h, w)
        if c != 'top' and rw:
            ww, hh = rw
        features[f'observation.images.{c}'] = {'dtype': 'video', 'shape': (hh, ww, 3), 'names': ['height', 'width', 'channels']}
    if crop:
        print(f'탑캠 자르기: x {crop[0]}~{crop[0] + crop[2]}, y {crop[1]}~{crop[1] + crop[3]} ({crop[2]}x{crop[3]})')
    if rw:
        print(f'손목캠 줄이기: {w}x{h} → {rw[0]}x{rw[1]}')

    LeRobotDataset = import_dataset()
    kw = dict(repo_id=a.repo_id, fps=fps, features=features, robot_type=a.robot_type, use_videos=True)
    if a.root:
        kw['root'] = os.path.expanduser(a.root)
    ds = LeRobotDataset.create(**kw)

    for d, meta in zip(eps, metas):
        z = np.load(os.path.join(a.src, d, 'data.npz'))
        S, A = z['state'].astype(np.float32), z['action'].astype(np.float32)
        if onehot:                                           # 목표 칸 원-핫 (에피소드 내내 같은 값)
            oh = np.zeros((len(S), 5), np.float32)
            oh[:, int(meta['target_slot']) - 1] = 1.0
            S = np.concatenate([S, oh], axis=1)
        vids = {c: read_video(os.path.join(a.src, d, f'{c}.mp4')) for c in cams}
        if crop and 'top' in vids:
            x0, y0, cw, ch = crop
            vids['top'] = [np.ascontiguousarray(f[y0:y0 + ch, x0:x0 + cw]) for f in vids['top']]
        if rw:
            import cv2
            for c in vids:
                if c != 'top':
                    vids[c] = [cv2.resize(f, tuple(rw), interpolation=cv2.INTER_AREA) for f in vids[c]]
        n = min([len(S)] + [len(v) for v in vids.values()])
        if n < len(S):
            print(f'  (참고) {d}: 영상 {min(len(v) for v in vids.values())} 프레임 < 데이터 {len(S)} → {n} 으로 자름')
        task = meta.get('task', 'bimanual insert')
        for i in range(n):
            fr = {'observation.state': S[i], 'action': A[i]}
            for c in cams:
                fr[f'observation.images.{c}'] = vids[c][i]
            try:
                ds.add_frame({**fr, 'task': task})          # v3 (0.4+)
            except (TypeError, ValueError, KeyError):
                ds.add_frame(fr, task=task)                 # 옛 버전
        ds.save_episode()
        print(f'  ✓ {d}: {n} 프레임' + ('' if meta.get('success') else ' (실패 표시)'))
    if hasattr(ds, 'finalize'):
        ds.finalize()
    # 추론 때 똑같이 자르고 줄이도록 전처리 정보를 데이터셋 안에 남김
    try:
        root = str(getattr(ds, 'root', '') or '')
        if root:
            os.makedirs(os.path.join(root, 'meta'), exist_ok=True)
            json.dump({'crop_top_xywh': crop, 'resize_wrist_wh': rw, 'source_size_wh': [w, h], 'cameras': cams,
                       'state_names': s_names, 'target_onehot': onehot},
                      open(os.path.join(root, 'meta', 'omx_preproc.json'), 'w'), indent=1)
            print(f'전처리 정보 저장: {root}/meta/omx_preproc.json')
    except Exception as e:
        print(f'(참고) 전처리 정보 저장 실패: {e}')
    print(f'완료: {len(eps)} 에피소드 → {a.repo_id}' + (f' ({a.root})' if a.root else ''))
    if a.push:
        try:
            ds.push_to_hub(private=a.private)
        except TypeError:
            ds.push_to_hub()
        print(f'Hub 업로드: https://huggingface.co/datasets/{a.repo_id}')


if __name__ == '__main__':
    main()
