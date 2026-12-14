#!/usr/bin/env python3
"""카메라 비교 (ROS·팔 없이): 카메라 하나를 열어 YOLO 자세 인식을 돌리고, 화면 안내대로 움직이면
초당 장수·손목 신뢰도·손 높이 범위·내민 손 점수를 ~/handover_logs/camcmp-<이름>-<시각>/ 에 저장한다.

  python cam_compare.py --dev /dev/video0 --name laptop
  python cam_compare.py --dev /dev/video2 --name lenovo --rot180     # 거꾸로 단 카메라

robot 은 끄고 실행 (카메라를 같이 못 씀). q = 일찍 끝내기.
"""
import argparse
import csv
import math
import os
import statistics
import time

import cv2
from ultralytics import YOLO

KP = {'ls': 5, 'rs': 6, 'le': 7, 're': 8, 'lw': 9, 'rw': 10}
STEPS = [(5, '준비: 그리퍼 앞 건네받는 자리에 서기'), (5, '두 손 다 내리고 가만히'),
         (5, '오른손을 그리퍼 높이로 내밀기'), (5, '오른손 더 높이'), (5, '오른손 더 낮게'),
         (5, '왼손을 그리퍼 높이로 내밀기'), (5, '두 손 다 내리기')]


def reach_score(p, side, min_conf=0.5):     # mobile_robot_mission/handover.py 와 같은 식
    sh, el, wr = p[side + 's'], p[side + 'e'], p[side + 'w']
    if min(sh[2], el[2], wr[2]) < min_conf:
        return None
    upper = math.hypot(el[0] - sh[0], el[1] - sh[1]) or 1.0
    return (el[1] - wr[1]) / upper + 0.5 * (1 - min(1.0, math.hypot(wr[0] - el[0], wr[1] - el[1]) / upper))


def step_at(t):
    acc = 0
    for i, (d, txt) in enumerate(STEPS):
        acc += d
        if t < acc:
            return i, txt, acc - t
    return None, '끝', 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dev', required=True)
    ap.add_argument('--name', required=True)
    ap.add_argument('--rot180', action='store_true')
    ap.add_argument('--device', default='0', help='YOLO: 0 = GPU, cpu')
    a = ap.parse_args()

    cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    ok, frame = cap.read()
    if not ok:
        raise SystemExit(f'{a.dev} 를 못 엶 (robot 이 켜져 있으면 끄고 다시)')
    print(f'{a.dev}: {frame.shape[1]}x{frame.shape[0]}, 요청 30fps')
    model = YOLO('yolo11n-pose.pt')

    out = os.path.expanduser(f'~/handover_logs/camcmp-{a.name}-{time.strftime("%Y%m%d-%H%M%S")}')
    os.makedirs(out, exist_ok=True)
    vw = cv2.VideoWriter(os.path.join(out, 'video.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 10, (640, 480))
    f = open(os.path.join(out, 'frames.csv'), 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'step', 'n_people'] + [f'{k}_{c}' for k in KP for c in 'uvc'] + ['reach_l', 'reach_r', 'yolo_ms'])
    t0, n, last_vw = time.time(), 0, 0.0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            t = time.time() - t0
            si, txt, left = step_at(t)
            if si is None:
                break
            if a.rot180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            frame = cv2.resize(frame, (640, 480))
            ty = time.time()
            res = model(frame, device=a.device, verbose=False)[0]
            yms = (time.time() - ty) * 1000
            p = None
            if res.keypoints is not None and len(res.boxes):
                areas = [(b[2] - b[0]) * (b[3] - b[1]) for b in res.boxes.xyxy.cpu().numpy()]
                i = max(range(len(areas)), key=areas.__getitem__)
                xy, cf = res.keypoints.xy.cpu().numpy()[i], res.keypoints.conf.cpu().numpy()[i]
                p = {k: (float(xy[j][0]), float(xy[j][1]), float(cf[j])) for k, j in KP.items()}
            row = [f'{t:.3f}', si, len(res.boxes) if res.boxes is not None else 0]
            for k in KP:
                row += [round(p[k][0], 1), round(p[k][1], 1), round(p[k][2], 2)] if p else ['', '', '']
            rl, rr = (reach_score(p, 'l'), reach_score(p, 'r')) if p else (None, None)
            row += ['' if rl is None else round(rl, 2), '' if rr is None else round(rr, 2), round(yms)]
            w.writerow(row)
            n += 1
            show = res.plot() if p else frame
            cv2.rectangle(show, (0, 0), (640, 30), (0, 0, 0), -1)
            cv2.putText(show, f'{si + 1}/{len(STEPS)} {left:.0f}s  fps {n / max(t, 1e-3):.1f}', (6, 21),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            print(f'\r[{si + 1}/{len(STEPS)}] {txt}  (남은 {left:.0f}초)      ', end='', flush=True)
            if t - last_vw >= 0.1:
                vw.write(show)
                last_vw = t
            cv2.imshow(a.name, show)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    finally:
        cap.release()
        vw.release()
        f.close()
        cv2.destroyAllWindows()
    dur = time.time() - t0
    print(f'\n저장: {out}\n{n}장 / {dur:.1f}초 = {n / dur:.1f} fps')


if __name__ == '__main__':
    main()
