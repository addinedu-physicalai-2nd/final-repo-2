"""학습 에피소드 화면을 지금 카메라 영상 위에 실시간으로 겹쳐 보여주는 도구 (카메라·타공판·공구 위치 맞추기용).

창에 지금 영상 + 기준 화면(에피소드 평균 또는 특정 에피소드)이 겹쳐 보이고,
아래에 '차이 점수'가 나온다. 카메라나 판을 움직이면서 점수가 가장 낮아지게 맞추면 된다.

LeRobot 가상환경의 OpenCV 는 창을 못 띄우는 버전(headless)이라 두 번에 나눠 실행:
  1) venv 에서 기준 화면만 뽑기 (한 번만)
     python align_cam.py --repo-id local/pick_axe --root ~/openarm_datasets/pick_axe \
         --key observation.images.top --export ~/align_ref_axe_top
  2) venv 끄고 시스템 파이썬으로 실시간 창 (policy·다른 카메라 프로그램은 끄고)
     /usr/bin/python3 align_cam.py --refs ~/align_ref_axe_top --dev /dev/video5

키:
  1 / 2 / 3   보기 방식: 1 겹침  2 차이 강조  3 좌우 반반(경계선 기준 비교)
  [ / ]       겹침 비율 (기준 화면 진하게/연하게)
  n / p       기준 에피소드 다음/이전,  m  에피소드 평균으로
  g           격자선 켜기/끄기
  s           지금 화면 저장 (align_<시각>.png)
  q / Esc     끝내기
"""
import argparse
import time

import cv2
import numpy as np

import glob
import os

p = argparse.ArgumentParser()
p.add_argument('--repo-id')
p.add_argument('--root')
p.add_argument('--export', help='1단계: 기준 화면을 이 폴더에 PNG 로 저장하고 끝')
p.add_argument('--refs', help='2단계: --export 로 만든 폴더')
p.add_argument('--key', default='observation.images.top', help='데이터셋 카메라 키')
p.add_argument('--dev', help='카메라 장치 (예: /dev/video5)')
p.add_argument('--episodes', type=int, nargs='*', default=None, help='생략하면 전부')
p.add_argument('--frame', type=int, default=0, help='에피소드에서 기준으로 쓸 프레임 (0 = 시작)')
p.add_argument('--width', type=int, default=1280)
p.add_argument('--height', type=int, default=720)
p.add_argument('--view-width', type=int, default=1280, help='창 가로 픽셀')
a = p.parse_args()


def to_bgr(t):
    arr = t.numpy() if hasattr(t, 'numpy') else np.asarray(t)
    if arr.ndim == 3 and arr.shape[0] in (1, 3):
        arr = arr.transpose(1, 2, 0)
    if arr.dtype != np.uint8:
        arr = (np.clip(arr, 0, 1) * 255).astype(np.uint8)
    return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)


if a.export:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    if not (a.repo_id and a.root):
        raise SystemExit('--export 에는 --repo-id 와 --root 가 필요')
    first = LeRobotDataset(a.repo_id, root=a.root, episodes=[0])
    if a.key not in first.meta.camera_keys:
        raise SystemExit(f'카메라 키 {a.key} 없음. 있는 키: {list(first.meta.camera_keys)}')
    eps = a.episodes if a.episodes else list(range(first.meta.total_episodes))
    out = os.path.expanduser(a.export)
    os.makedirs(out, exist_ok=True)
    print(f'기준 화면 저장 중 ({len(eps)} 에피소드) → {out}')
    for ep in eps:
        ds = LeRobotDataset(a.repo_id, root=a.root, episodes=[ep])
        cv2.imwrite(os.path.join(out, f'ep{ep:03d}.png'), to_bgr(ds[min(a.frame, len(ds) - 1)][a.key]))
    raise SystemExit('완료. 이제 venv 를 끄고: /usr/bin/python3 align_cam.py --refs ' + out + ' --dev /dev/videoN')

if not (a.refs and a.dev):
    raise SystemExit('실시간 창: --refs <폴더> --dev <장치>  (먼저 venv 에서 --export)')
files = sorted(glob.glob(os.path.join(os.path.expanduser(a.refs), 'ep*.png')))
if not files:
    raise SystemExit(f'{a.refs} 에 ep*.png 없음')
refs = [cv2.imread(f) for f in files]
eps = [int(os.path.basename(f)[2:5]) for f in files]
H, W = refs[0].shape[:2]
mean = np.mean(np.stack(refs).astype(np.float32), axis=0).astype(np.uint8)
print(f'데이터셋 해상도 {W}x{H}')

cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
ok, f = cap.read()
if not ok:
    raise SystemExit(f'{a.dev} 에서 화면을 못 읽음 (다른 프로그램이 쓰는 중인지 확인)')
print(f'카메라 해상도 {f.shape[1]}x{f.shape[0]}' + ('' if f.shape[:2] == (H, W) else '  ← 데이터셋과 다름! 화각이 달라 보일 수 있음'))

mode, alpha, ref_i, grid = 1, 0.5, -1, True     # ref_i -1 = 평균
win = 'align_cam (q: 끝)'
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
best = None
while True:
    ok, f = cap.read()
    if not ok:
        continue
    cur = cv2.resize(f, (W, H))
    ref = mean if ref_i < 0 else refs[ref_i]
    g_cur = cv2.GaussianBlur(cv2.cvtColor(cur, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    g_ref = cv2.GaussianBlur(cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    diff = cv2.absdiff(g_cur, g_ref)
    score = float(diff.mean())
    best = score if best is None else min(best, score)

    if mode == 1:
        view = cv2.addWeighted(cur, 1 - alpha, ref, alpha, 0)
    elif mode == 2:
        d = cv2.convertScaleAbs(diff, alpha=3)
        view = cv2.applyColorMap(d, cv2.COLORMAP_JET)
    else:
        view = cur.copy()
        view[:, W // 2:] = ref[:, W // 2:]
        cv2.line(view, (W // 2, 0), (W // 2, H), (0, 255, 255), 2)
    if grid:
        for x in range(0, W, W // 8):
            cv2.line(view, (x, 0), (x, H), (0, 255, 0), 1)
        for y in range(0, H, H // 6):
            cv2.line(view, (0, y), (W, y), (0, 255, 0), 1)

    name = 'mean' if ref_i < 0 else f'ep{eps[ref_i]}'
    label = ['', f'overlay {alpha:.1f}', 'diff x3', 'split L=now R=ref'][mode]
    txt = f'ref {name} | {label} | score {score:5.1f} (best {best:5.1f}, lower = closer)'
    cv2.rectangle(view, (0, 0), (W, 34), (0, 0, 0), -1)
    cv2.putText(view, txt, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    show = cv2.resize(view, (a.view_width, int(H * a.view_width / W)))
    cv2.imshow(win, show)

    k = cv2.waitKey(1) & 0xFF
    if k in (ord('q'), 27):
        break
    elif k in (ord('1'), ord('2'), ord('3')):
        mode = k - ord('0')
    elif k == ord('['):
        alpha = min(0.9, alpha + 0.1)
    elif k == ord(']'):
        alpha = max(0.1, alpha - 0.1)
    elif k == ord('n'):
        ref_i = (ref_i + 1) % len(refs)
        best = None
    elif k == ord('p'):
        ref_i = (ref_i - 1) % len(refs)
        best = None
    elif k == ord('m'):
        ref_i, best = -1, None
    elif k == ord('g'):
        grid = not grid
    elif k == ord('s'):
        fn = f'align_{time.strftime("%H%M%S")}.png'
        cv2.imwrite(fn, view)
        print(f'저장: {fn}')

cap.release()
cv2.destroyAllWindows()

