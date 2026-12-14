#!/usr/bin/env python3
"""위 카메라를 찍어 둔 사진과 나란히 보며 맞추기. 아무 파일도 저장·덮어쓰지 않음.

  [노트북, mobile_robot venv, 정책 노드는 끈 상태]
  python -I il_cam_compare.py <찍어 둔 사진>            (기본: 위 카메라 HCAM01N)
  python -I il_cam_compare.py <사진> --cam wrist        (손목 카메라)

창: 왼쪽 = 찍어 둔 사진, 오른쪽 = 지금 화면. 둘 다 같은 격자선 (맞출 때 기준).
  o = 오른쪽을 겹쳐 보기(지금 60% + 사진 40%) 켜기/끄기
  d = 오른쪽을 차이 보기(다른 곳만 밝게) 켜기/끄기
  q = 끝
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from il_common import CAMS, cam_path  # noqa: E402

W, H = 640, 480


def grid(img):
    import cv2
    out = img.copy()
    for i in range(1, 4):
        cv2.line(out, (W * i // 4, 0), (W * i // 4, H), (0, 255, 255), 1)
        cv2.line(out, (0, H * i // 4), (W, H * i // 4), (0, 255, 255), 1)
    cv2.line(out, (W // 2, 0), (W // 2, H), (0, 0, 255), 1)       # 가운데 세로·가로는 빨강
    cv2.line(out, (0, H // 2), (W, H // 2), (0, 0, 255), 1)
    return out


def label(img, text):
    import cv2
    cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return img


def main():
    import cv2
    import numpy as np
    ap = argparse.ArgumentParser()
    ap.add_argument('ref', help='찍어 둔 사진 파일')
    ap.add_argument('--cam', default='top', choices=list(CAMS))
    a = ap.parse_args()

    ref = cv2.imread(os.path.expanduser(a.ref))
    if ref is None:
        sys.exit(f'사진을 못 읽음: {a.ref}')
    ref = cv2.resize(ref, (W, H))
    p = cam_path(CAMS[a.cam])
    if p is None:
        sys.exit(f'{a.cam} 카메라({CAMS[a.cam]})를 못 찾음 (정책 노드·il_run 이 쓰고 있으면 끄기)')
    cap = cv2.VideoCapture(p, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    print(f'  {a.cam}: {p}\n  o = 겹쳐 보기   d = 차이 보기   q = 끝')
    mode = ''
    while True:
        ok, f = cap.read()
        f = cv2.resize(f, (W, H)) if ok else np.zeros((H, W, 3), np.uint8)
        if mode == 'o':
            right = label(grid(cv2.addWeighted(f, 0.6, ref, 0.4, 0)), 'now + photo')
        elif mode == 'd':
            right = label(cv2.absdiff(f, ref), 'difference (dark = same)')
        else:
            right = label(grid(f), 'now')
        left = label(grid(ref), 'photo')
        try:
            cv2.imshow('cam compare (o=overlay, d=diff, q=quit)', np.hstack([left, right]))
        except cv2.error:
            sys.exit('이 파이썬의 OpenCV 는 화면을 못 띄웁니다 (headless). mobile_robot venv 에서 실행하세요.')
        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            break
        if key in (ord('o'), ord('d')):
            mode = '' if mode == chr(key) else chr(key)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
