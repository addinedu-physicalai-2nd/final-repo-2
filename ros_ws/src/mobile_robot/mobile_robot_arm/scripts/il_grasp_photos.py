#!/usr/bin/env python3
"""잡기 사진(il_grasp_img)을 한 장으로 모음 → 올려서 보기 쉽게 (읽기만, 12-09).

  python3 il_grasp_photos.py            # 오늘, 가장 최근 6판
  python3 il_grasp_photos.py -n 10

한 줄 = 한 판: 쥔 뒤 손목 | 들어 올린 뒤 손목 | 쥔 뒤 위 | 들어 올린 뒤 위. 결과: il_grasp_img/sheet.jpg
"""
import argparse
import glob
import os
import time

import cv2
import numpy as np

COLS = [('held', 'wrist'), ('lifted', 'wrist'), ('held', 'top'), ('lifted', 'top')]
W, H = 320, 240


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('day', nargs='?', default=time.strftime('%Y%m%d'))
    ap.add_argument('-n', type=int, default=6)
    a = ap.parse_args()
    d = os.path.expanduser(f'~/robot_logs/{a.day}/il_grasp_img')
    runs = sorted({os.path.basename(p).split('_')[0] for p in glob.glob(os.path.join(d, '*_*_*.jpg'))})[-a.n:]
    if not runs:
        raise SystemExit(f'사진 없음: {d}')
    rows = []
    for r in runs:
        tiles = []
        for phase, cam in COLS:
            img = cv2.imread(os.path.join(d, f'{r}_{phase}_{cam}.jpg'))
            img = cv2.resize(img, (W, H)) if img is not None else np.zeros((H, W, 3), np.uint8)
            cv2.putText(img, f'{r[-6:]} {phase} {cam}', (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
            cv2.putText(img, f'{r[-6:]} {phase} {cam}', (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            tiles.append(img)
        rows.append(np.hstack(tiles))
    out = os.path.join(d, 'sheet.jpg')
    cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 80])
    print(out)


if __name__ == '__main__':
    main()
