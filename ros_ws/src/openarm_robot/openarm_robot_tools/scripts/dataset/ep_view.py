#!/usr/bin/env python3
"""LeRobot v3 데이터셋을 에피소드별로 보기 — 카메라 한 개의 장면을 시간 순으로 잘라 한 장에 모음.

  # 손목캠, 에피소드마다 0/25/50/75/95% 시점 5장 → 10 에피소드씩 PNG
  python ep_view.py hang_hammer
  python ep_view.py hang_hammer --cam top --frac 0,0.5
  # 에피소드 하나를 mp4 로 꺼내기 (보통 플레이어로 재생)
  python ep_view.py hang_hammer --ep 7 --export

결과: ~/openarm_logs/ep_view/<데이터셋>_<캠>_pN.png  (eog / xdg-open 으로 열기)
LeRobot 가상환경(.venv_lerobot) 에서 실행 (PyAV 로 AV1 영상 읽음).
"""
import argparse
import glob
import json
import os

import av
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw

p = argparse.ArgumentParser()
p.add_argument('dataset', help='이름(local/ 아래) 또는 폴더 경로')
p.add_argument('--cam', default='wrist')
p.add_argument('--frac', default='0,0.25,0.5,0.75,0.95', help='에피소드 안 시점 (0~1)')
p.add_argument('--per-page', type=int, default=10)
p.add_argument('--cols', type=int, default=5, help='시점이 하나일 때 한 줄에 에피소드 몇 개 (격자)')
p.add_argument('--width', type=int, default=256, help='장면 하나 가로 px')
p.add_argument('--ep', type=int, default=None, help='이 에피소드만')
p.add_argument('--export', action='store_true', help='--ep 를 mp4 로 저장')
p.add_argument('--out', default='~/openarm_logs/ep_view')
a = p.parse_args()

root = a.dataset if os.path.isdir(os.path.expanduser(a.dataset)) else f'~/.cache/huggingface/lerobot/local/{a.dataset}'
root = os.path.expanduser(root)
name = os.path.basename(root.rstrip('/'))
info = json.load(open(f'{root}/meta/info.json'))
key = f'observation.images.{a.cam}'
if key not in info['features']:
    raise SystemExit(f'{a.cam} 캠 없음. 있는 캠: {[k.split(".")[-1] for k in info["features"] if k.startswith("observation.images.")]}')
eps = pd.concat([pd.read_parquet(f) for f in sorted(glob.glob(f'{root}/meta/episodes/*/*.parquet'))], ignore_index=True)
eps = eps.sort_values('episode_index')
if a.ep is not None:
    eps = eps[eps['episode_index'] == a.ep]
    if eps.empty:
        raise SystemExit(f'에피소드 {a.ep} 없음')
out = os.path.expanduser(a.out)
os.makedirs(out, exist_ok=True)
print(f'{name}: 에피소드 {len(eps)}개, 캠 {a.cam}')


def vpath(r):
    return os.path.join(root, info['video_path'].format(video_key=key, chunk_index=int(r[f'videos/{key}/chunk_index']),
                                                       file_index=int(r[f'videos/{key}/file_index'])))


class Reader:
    def __init__(self):
        self.path, self.c, self.s = None, None, None

    def open(self, path):
        if path != self.path:
            if self.c:
                self.c.close()
            self.c = av.open(path)
            self.s = self.c.streams.video[0]
            self.path = path

    def frame_at(self, path, t):
        self.open(path)
        self.c.seek(int(max(0.0, t - 0.5) / self.s.time_base), stream=self.s, backward=True)
        last = None
        for fr in self.c.decode(self.s):
            last = fr
            if fr.time is not None and fr.time >= t - 1e-3:
                break
        return last.to_image() if last else None

    def frames(self, path, t0, t1):
        self.open(path)
        self.c.seek(int(max(0.0, t0 - 0.5) / self.s.time_base), stream=self.s, backward=True)
        for fr in self.c.decode(self.s):
            if fr.time is None or fr.time < t0 - 1e-3:
                continue
            if fr.time >= t1:
                break
            yield fr


rd = Reader()

if a.export:
    r = eps.iloc[0]
    t0, t1 = float(r[f'videos/{key}/from_timestamp']), float(r[f'videos/{key}/to_timestamp'])
    dst = f'{out}/{name}_{a.cam}_ep{a.ep}.mp4'
    oc = av.open(dst, 'w')
    st = None
    for fr in rd.frames(vpath(r), t0, t1):
        if st is None:
            for codec in ('libx264', 'h264', 'mpeg4'):
                try:
                    st = oc.add_stream(codec, rate=info['fps'])
                    break
                except Exception:  # noqa: BLE001
                    continue
            st.width, st.height, st.pix_fmt = fr.width, fr.height, 'yuv420p'
        for pk in st.encode(fr.reformat(format='yuv420p')):
            oc.mux(pk)
    for pk in st.encode():
        oc.mux(pk)
    oc.close()
    print(f'저장: {dst} ({t1 - t0:.1f}s)')
    raise SystemExit

fracs = [float(x) for x in a.frac.split(',')]
rows = []
for _, r in eps.iterrows():
    t0, t1 = float(r[f'videos/{key}/from_timestamp']), float(r[f'videos/{key}/to_timestamp'])
    ims = []
    for fx in fracs:
        im = rd.frame_at(vpath(r), t0 + (t1 - t0) * fx)
        if im is None:
            im = Image.new('RGB', (640, 480))
        h = int(im.height * a.width / im.width)
        ims.append(im.resize((a.width, h)))
    rows.append((int(r['episode_index']), t1 - t0, ims))
    print(f'  ep {int(r["episode_index"])} ({t1 - t0:.1f}s)')

if len(fracs) == 1:   # 시점 하나 → 에피소드를 격자로 한 장에
    w, h = a.width, rows[0][2][0].height
    nr = (len(rows) + a.cols - 1) // a.cols
    sheet = Image.new('RGB', (w * a.cols, (h + 18) * nr), 'white')
    d = ImageDraw.Draw(sheet)
    for i, (e, dur, ims) in enumerate(rows):
        x, y = (i % a.cols) * w, (i // a.cols) * (h + 18)
        d.text((x + 4, y + 2), f'ep {e}  ({dur:.0f}s)', fill='black')
        sheet.paste(ims[0], (x, y + 18))
    dst = f'{out}/{name}_{a.cam}_at{int(fracs[0] * 100)}.png'
    sheet.save(dst)
    print(f'저장: {dst}')
    raise SystemExit

lab = 70
for pg in range(0, len(rows), a.per_page):
    chunk = rows[pg:pg + a.per_page]
    h = chunk[0][2][0].height
    sheet = Image.new('RGB', (lab + a.width * len(fracs), 22 + h * len(chunk)), 'white')
    d = ImageDraw.Draw(sheet)
    for j, fx in enumerate(fracs):
        d.text((lab + a.width * j + 4, 4), f'{int(fx * 100)}%', fill='black')
    for i, (e, dur, ims) in enumerate(chunk):
        y = 22 + h * i
        d.text((4, y + 4), f'ep {e}', fill='black')
        d.text((4, y + 20), f'{dur:.0f}s', fill='gray')
        for j, im in enumerate(ims):
            sheet.paste(im, (lab + a.width * j, y))
    dst = f'{out}/{name}_{a.cam}_p{pg // a.per_page + 1}.png'
    sheet.save(dst)
    print(f'저장: {dst}')
