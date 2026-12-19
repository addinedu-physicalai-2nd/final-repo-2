#!/usr/bin/env python3
"""모방학습 카메라 맞추기 (D29): 탑뷰·손목 화면을 띄우고, 저장해 둔 기준 사진을 반투명하게 겹쳐 보여 줌.

  [노트북, mobile_robot venv, robot 끈 상태]  python -I il_cam.py
    창에서  s = 지금 화면을 기준으로 저장 (처음 한 번, 카메라를 맞춘 뒤)
            g = 겹쳐 보기 켜기/끄기
            q = 끝
  녹화·실행 전에 켜서, 탑뷰가 기준 사진과 겹치는지(틀어지지 않았는지) 보고 맞춘다.
  12-10: 위 카메라 화면에 '어긋남 N px' 를 숫자로 (정책 노드 📐 와 같은 위상 상관). 초록 = 10px 이하.
         기준 사진이 이미 있으면 s 를 2초 안에 두 번 눌러야 덮어씀 (실수로 정답 사진을 바꾸지 않게).
  손목 카메라는 팔과 같이 움직이므로 팔이 같은 자세(칸 위)일 때만 비교 의미가 있음.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from il_common import CAMS, cam_path  # noqa: E402  (LeRobot 없이: mobile_robot venv 에서도)

REF = os.path.expanduser('~/il_data/cam_ref')
WARN_PX = 10.0          # il_grasp.TOP_WARN_PX 와 같음


def shift(img, ref):
    """il_grasp.top_shift 와 같은 계산 (여기는 BGR). (dx, dy, 거리 px, 믿음)"""
    import cv2
    import numpy as np

    def g(x):
        x = cv2.cvtColor(x, cv2.COLOR_BGR2GRAY)
        return cv2.resize(x, (320, 240), interpolation=cv2.INTER_AREA).astype(np.float32)
    win = cv2.createHanningWindow((320, 240), cv2.CV_32F)
    (dx, dy), resp = cv2.phaseCorrelate(g(ref), g(img), win)
    dx, dy = dx * img.shape[1] / 320.0, dy * img.shape[0] / 240.0
    return dx, dy, float(np.hypot(dx, dy)), float(resp)


def main():
    import cv2
    import numpy as np
    os.makedirs(REF, exist_ok=True)
    caps = {}
    for k, name in CAMS.items():
        p = cam_path(name)
        if p is None:
            sys.exit(f'{k} 카메라({name})를 못 찾음')
        c = cv2.VideoCapture(int(p.replace('/dev/video', '')), cv2.CAP_V4L2)   # 번호로 엶 (12-18: 경로 이름으로는 '캡처 못 함' 경고 뒤 검은 화면)
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))   # 녹화·실행(il_common)과 같게, 두 대가 USB 대역을 덜 씀
        c.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        c.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        caps[k] = c
        print(f'  {k}: {p}')
    refs = {k: cv2.imread(os.path.join(REF, f'{k}.jpg')) for k in caps}
    overlay = True
    s_t = 0.0                       # 덮어쓰기 확인 (s 두 번)
    n = 0
    print('  s = 기준 저장   g = 겹쳐 보기 켜기/끄기   q = 끝')
    while True:
        frames = {}
        for k, c in caps.items():
            ok, f = c.read()
            if not ok and n % 30 == 0:
                print(f'  ⚠️ {k} 카메라 영상이 안 들어옴 (검은 화면) → USB 다시 꽂기')
            frames[k] = f if ok else np.zeros((480, 640, 3), np.uint8)
        shown = []
        for k, f in frames.items():
            v = f.copy()
            if overlay and refs.get(k) is not None and refs[k].shape == v.shape:
                v = cv2.addWeighted(v, 0.6, refs[k], 0.4, 0)
            cv2.putText(v, k + (' + ref' if overlay and refs.get(k) is not None else ''), (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
            if k == 'top' and refs.get(k) is not None and refs[k].shape == f.shape:
                dx, dy, d, r = shift(f, refs[k])
                cv2.putText(v, f'shift {d:.1f}px (dx {dx:+.1f} dy {dy:+.1f}) conf {r:.2f}', (10, 465),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 0) if d <= WARN_PX else (0, 0, 255), 2)
                n += 1
                if n % 30 == 0:
                    print(f'  위 카메라 어긋남 {d:.1f}px (dx {dx:+.1f}, dy {dy:+.1f}, 믿음 {r:.2f})', flush=True)
            shown.append(v)
        shown = [cv2.resize(v, (640, 480)) for v in shown]
        try:
            cv2.imshow('il_cam (s=save ref, g=overlay, q=quit)', np.hstack(shown))
        except cv2.error:
            sys.exit('이 파이썬의 OpenCV 는 화면을 못 띄웁니다 (headless). mobile_robot venv 에서 실행하세요.')
        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            break
        if key == ord('g'):
            overlay = not overlay
        if key == ord('s'):
            if any(r is not None for r in refs.values()) and time.time() - s_t > 2.0:
                s_t = time.time()
                print('  ⚠️ 기준 사진이 이미 있음: 덮어쓰려면 2초 안에 s 를 한 번 더', flush=True)
                continue
            for k, f in frames.items():
                cv2.imwrite(os.path.join(REF, f'{k}.jpg'), f)
            refs = {k: f.copy() for k, f in frames.items()}
            print(f'  기준 저장: {REF}  ({time.strftime("%H:%M:%S")})')
    for c in caps.values():
        c.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
