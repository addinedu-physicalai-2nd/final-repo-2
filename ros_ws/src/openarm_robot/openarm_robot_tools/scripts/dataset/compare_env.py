"""학습 에피소드의 카메라 화면과 지금 실물 카메라 화면을 나란히 비교 (공구·타공판·카메라 위치가 바뀌었는지 확인용).

카메라마다 PNG 한 장:
  윗줄  : 에피소드별 시작 프레임 (--frame 으로 다른 프레임도 가능)
  아랫줄: [에피소드 평균] [지금 화면] [지금 50% + 평균 50% 겹침] [차이 강조]
  겹침에서 물체가 두 겹으로 보이거나, 차이 강조에서 밝게 보이는 곳이 학습 때와 달라진 부분

사용 (LeRobot 가상환경, policy·카메라를 쓰는 다른 프로그램은 끄고):
  python compare_env.py --repo-id local/pick_axe --root <데이터셋 경로> \
      --cam observation.images.top=/dev/v4l/by-path/<top 캠> \
      --cam observation.images.wrist=/dev/v4l/by-path/<wrist 캠> \
      --out compare_axe
  --cam 을 빼면 데이터셋 화면만 정리 (5090 에서도 실행 가능)
  카메라 키 이름은 실행하면 처음에 출력됨
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from lerobot.datasets.lerobot_dataset import LeRobotDataset

p = argparse.ArgumentParser()
p.add_argument('--repo-id', required=True)
p.add_argument('--root', required=True)
p.add_argument('--episodes', type=int, nargs='*', default=None, help='생략하면 전부')
p.add_argument('--frame', type=int, default=0, help='각 에피소드에서 볼 프레임 번호 (0 = 시작)')
p.add_argument('--cam', action='append', default=[], help='카메라키=장치경로 (지금 화면 캡처)')
p.add_argument('--width', type=int, default=1280)
p.add_argument('--height', type=int, default=720)
p.add_argument('--thumb', type=int, default=320, help='썸네일 가로 픽셀')
p.add_argument('--out', default='compare_env')
a = p.parse_args()

meta_ds = LeRobotDataset(a.repo_id, root=a.root, episodes=[0])
keys = list(meta_ds.meta.camera_keys)
n_ep = meta_ds.meta.total_episodes
eps = a.episodes if a.episodes else list(range(n_ep))
print(f'카메라 키: {keys}')
print(f'에피소드 {n_ep}개 중 {eps} 프레임 {a.frame}')


def to_img(t):
    arr = t.numpy() if hasattr(t, 'numpy') else np.asarray(t)
    if arr.ndim == 3 and arr.shape[0] in (1, 3):
        arr = arr.transpose(1, 2, 0)
    if arr.dtype != np.uint8:
        arr = (np.clip(arr, 0, 1) * 255).astype(np.uint8)
    return arr


frames = {k: [] for k in keys}
for ep in eps:
    ds = LeRobotDataset(a.repo_id, root=a.root, episodes=[ep])
    idx = min(a.frame, len(ds) - 1)
    item = ds[idx]
    for k in keys:
        frames[k].append(to_img(item[k]))
    print(f'  ep{ep}: {len(ds)} 프레임')

now = {}
if a.cam:
    import cv2
    for spec in a.cam:
        k, dev = spec.split('=', 1)
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        img = None
        for _ in range(15):              # 자동 노출이 자리 잡을 때까지 몇 장 버림
            ok, f = cap.read()
            if ok:
                img = f
        cap.release()
        if img is None:
            print(f'  {k}: {dev} 에서 화면을 못 읽음')
            continue
        now[k] = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def thumb(arr, label, w):
    im = Image.fromarray(arr)
    im = im.resize((w, int(im.height * w / im.width)))
    ImageDraw.Draw(im).text((6, 4), label, fill=(255, 255, 0))
    return im


out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
for k in keys:
    fs = frames[k]
    h, w = fs[0].shape[:2]
    mean = np.mean(np.stack(fs).astype(np.float32), axis=0).astype(np.uint8)
    top = [thumb(f, f'ep{e}', a.thumb) for f, e in zip(fs, eps)]
    bottom = [thumb(mean, 'mean', a.thumb)]
    if k in now:
        cur = np.asarray(Image.fromarray(now[k]).resize((w, h)))
        blend = ((cur.astype(np.uint16) + mean) // 2).astype(np.uint8)
        diff = np.abs(cur.astype(np.int16) - mean.astype(np.int16)).max(axis=2)
        diff = np.clip(diff * 3, 0, 255).astype(np.uint8)
        bottom += [thumb(cur, 'now', a.thumb), thumb(blend, 'now+mean', a.thumb),
                   thumb(np.stack([diff] * 3, axis=2), 'diff x3', a.thumb)]
        Image.fromarray(cur).save(out / f'{k.split(".")[-1]}_now.png')
    th = top[0].height
    cols = max(len(top), len(bottom))
    per_row = min(cols, 6)
    rows_top = (len(top) + per_row - 1) // per_row
    sheet = Image.new('RGB', (per_row * a.thumb, (rows_top + 1) * th), (30, 30, 30))
    for i, im in enumerate(top):
        sheet.paste(im, ((i % per_row) * a.thumb, (i // per_row) * th))
    for i, im in enumerate(bottom):
        sheet.paste(im, (i * a.thumb, rows_top * th))
    name = out / f'{k.split(".")[-1]}.png'
    sheet.save(name)
    print(f'저장: {name}')

