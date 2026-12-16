#!/usr/bin/env python3
"""도킹 마커 사진 (ROS·바퀴·팔 없이, 2026-12-14 D83): 아래 카메라(Lenovo)로 마커를 보고 s 로 사진 + 숫자를 저장한다.

핑키를 손으로 '도킹해야 하는 자리'에 둔 채 찍으면, 그 사진이 도킹 목표(기준)가 된다.
화면에: 마커 종류(자동으로 찾음)·id·한 변 px·가운데(u,v)·화면 가운데에서 떨어진 정도.
--size-cm(검은 네모 한 변)·--dist-cm(렌즈→마커 앞뒤 거리)를 주면 초점 거리(px)와 1px 당 mm 도 계산.

  python3 scripts/dock_snap.py --station openarm_left --size-cm 5 --dist-cm 30 --cam-h-cm 12 --marker-h-cm 15

키: s = 저장, r = 마커 종류 다시 찾기, q = 끝. robot 은 끄고 실행 (같은 카메라를 같이 못 씀).
저장: ~/dock_snaps/<시각>_<자리>.jpg (원본) · _ann.jpg (표시 그린 것) · dock_snaps.jsonl (숫자 한 줄)
"""
import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'mobile_robot_perception'))
from mobile_robot_perception.camera import describe, find_cameras  # noqa: E402

DICTS = ['DICT_4X4_50', 'DICT_5X5_50', 'DICT_6X6_50', 'DICT_7X7_50', 'DICT_ARUCO_ORIGINAL',
         'DICT_APRILTAG_36h11', 'DICT_APRILTAG_25h9', 'DICT_APRILTAG_16h5',
         'DICT_4X4_1000', 'DICT_5X5_1000', 'DICT_6X6_1000', 'DICT_7X7_1000']


def log(icon, text):
    print(f'{time.strftime("%H:%M:%S")} {icon} {text}', flush=True)


class Detector:
    """OpenCV 4.7+ (ArucoDetector) 와 예전 API (detectMarkers) 둘 다."""

    def __init__(self, name):
        self.name = name
        d = getattr(cv2.aruco, name)
        new = hasattr(cv2.aruco, 'ArucoDetector')
        self.dict = cv2.aruco.getPredefinedDictionary(d) if hasattr(cv2.aruco, 'getPredefinedDictionary') \
            else cv2.aruco.Dictionary_get(d)
        params = cv2.aruco.DetectorParameters() if new else cv2.aruco.DetectorParameters_create()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX     # 모서리를 1px 아래까지
        self.det = cv2.aruco.ArucoDetector(self.dict, params) if new else None
        self.params = params

    def detect(self, gray):
        if self.det is not None:
            corners, ids, _ = self.det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2)) for i, c in zip(ids.flatten(), corners)]


def find_dict(gray, dets):
    """마커 종류를 모를 때: 모든 종류로 찾아 보고 처음 잡힌 것."""
    for d in dets:
        found = d.detect(gray)
        if found:
            return d, found
    return None, []


def measure(c, w, h):
    sides = [float(np.linalg.norm(c[i] - c[(i + 1) % 4])) for i in range(4)]
    u, v = c.mean(axis=0)
    top = c[1] - c[0]                                    # 위 변 방향 → 화면에서 기울어진 각
    return {'side_px': round(sum(sides) / 4, 2), 'side_min_px': round(min(sides), 2), 'side_max_px': round(max(sides), 2),
            'u': round(float(u), 1), 'v': round(float(v), 1),
            'du': round(float(u - w / 2), 1), 'dv': round(float(v - h / 2), 1),
            'roll_deg': round(math.degrees(math.atan2(top[1], top[0])), 2),
            'corners': [[round(float(x), 2), round(float(y), 2)] for x, y in c]}


def scale(m, a):
    """자로 잰 크기·거리가 있으면 초점 거리(px)와 1px 당 mm (그 거리에서)."""
    out = {}
    if a.size_cm:
        out['mm_per_px'] = round(a.size_cm * 10 / m['side_px'], 3)
        if a.dist_cm:
            out['f_px'] = round(m['side_px'] * a.dist_cm / a.size_cm, 1)
    return out


def draw(img, dname, found, a):
    h, w = img.shape[:2]
    out = img.copy()
    cv2.line(out, (w // 2, 0), (w // 2, h), (128, 128, 128), 1)
    cv2.line(out, (0, h // 2), (w, h // 2), (128, 128, 128), 1)
    y = 30
    if not found:
        cv2.putText(out, 'no marker', (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    for mid, c in found:
        m = measure(c, w, h)
        cv2.polylines(out, [c.astype(np.int32)], True, (0, 255, 0), 2)
        cv2.circle(out, (int(m['u']), int(m['v'])), 4, (0, 0, 255), -1)
        s = scale(m, a)
        txt = (f"{dname.replace('DICT_', '')} id{mid} side {m['side_px']:.1f}px "
               f"center ({m['du']:+.0f},{m['dv']:+.0f}) roll {m['roll_deg']:+.1f}"
               + (f" {s['mm_per_px']:.2f}mm/px" if 'mm_per_px' in s else ''))
        cv2.putText(out, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        y += 26
    cv2.putText(out, 's=save r=rescan q=quit', (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--station', default='dock', help='자리 이름 (openarm_left / openarm_right / assembly)')
    ap.add_argument('--camera-name', default='Lenovo FHD Webcam')
    ap.add_argument('--dev', default='', help='직접 /dev/videoN (주면 이름 찾기 안 함)')
    ap.add_argument('--width', type=int, default=1920)
    ap.add_argument('--height', type=int, default=1080)
    ap.add_argument('--no-rot180', action='store_true', help='아래 카메라는 거꾸로 달려 기본으로 180° 돌림')
    ap.add_argument('--dict', default='', help='마커 종류 (예 DICT_4X4_50). 비우면 자동')
    ap.add_argument('--size-cm', type=float, default=0.0, help='검은 네모 한 변 (cm)')
    ap.add_argument('--dist-cm', type=float, default=0.0, help='렌즈 → 마커 앞뒤 거리 (cm)')
    ap.add_argument('--cam-h-cm', type=float, default=0.0, help='바닥 → 렌즈 높이 (cm)')
    ap.add_argument('--marker-h-cm', type=float, default=0.0, help='바닥 → 마커 가운데 높이 (cm)')
    ap.add_argument('--out', default='~/dock_snaps')
    a = ap.parse_args()

    if not hasattr(cv2, 'aruco'):
        sys.exit(f'이 파이썬의 OpenCV({cv2.__version__})에 aruco 가 없음 → 다른 venv 로 (il_ros 등) 또는 pip install opencv-contrib-python')
    dev = a.dev or (find_cameras(a.camera_name) or [None])[0]
    if not dev:
        sys.exit(f'카메라 "{a.camera_name}" 를 못 찾음. 찾은 카메라: {describe()}')
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    ok, img = cap.read()
    if not ok:
        sys.exit(f'{dev} 영상이 안 옴 → robot 이 쥐고 있는지 확인: fuser -v /dev/video*')
    h, w = img.shape[:2]
    log('📷', f'{dev} "{a.camera_name}" {w}x{h} (요청 {a.width}x{a.height}), 180°={not a.no_rot180}, OpenCV {cv2.__version__}')

    names = [a.dict] if a.dict else DICTS
    dets = [Detector(n) for n in names if hasattr(cv2.aruco, n)]
    cur = None
    out_dir = os.path.expanduser(a.out)
    os.makedirs(out_dir, exist_ok=True)
    win = 'dock_snap'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)
    last_note = 0.0
    while True:
        ok, img = cap.read()
        if not ok:
            log('⚠️', '영상 끊김')
            time.sleep(0.2)
            continue
        if not a.no_rot180:
            img = cv2.rotate(img, cv2.ROTATE_180)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if cur is None:
            cur, found = find_dict(gray, dets)
            if cur:
                log('🎯', f'마커 종류 = {cur.name}')
        else:
            found = cur.detect(gray)
        if not found and time.time() - last_note > 5:
            log('👀', '마커 안 보임 (조명·반사·화면 밖인지 확인)')
            last_note = time.time()
        cv2.imshow(win, draw(img, cur.name if cur else '?', found, a))
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if k == ord('r'):
            cur = None
            log('🔄', '마커 종류 다시 찾기')
        if k == ord('s'):
            stamp = time.strftime('%Y%m%d_%H%M%S')
            base = os.path.join(out_dir, f'{stamp}_{a.station}')
            cv2.imwrite(base + '.jpg', img)
            cv2.imwrite(base + '_ann.jpg', draw(img, cur.name if cur else '?', found, a))
            rec = {'time': stamp, 'station': a.station, 'dev': dev, 'w': w, 'h': h, 'rot180': not a.no_rot180,
                   'dict': cur.name if cur else None, 'size_cm': a.size_cm, 'dist_cm': a.dist_cm,
                   'cam_h_cm': a.cam_h_cm, 'marker_h_cm': a.marker_h_cm,
                   'markers': [{'id': mid, **measure(c, w, h), **scale(measure(c, w, h), a)} for mid, c in found]}
            with open(os.path.join(out_dir, 'dock_snaps.jsonl'), 'a') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
            if found:
                m = rec['markers'][0]
                log('💾', f"{base}.jpg — id{m['id']} 한 변 {m['side_px']}px, 가운데에서 ({m['du']:+.0f},{m['dv']:+.0f})px"
                    + (f", {m['mm_per_px']}mm/px" if 'mm_per_px' in m else '') + (f", f≈{m['f_px']}px" if 'f_px' in m else ''))
            else:
                log('💾', f'{base}.jpg — 마커 안 보이는 채로 저장')
    cap.release()
    cv2.destroyAllWindows()
    log('✅', '종료 (카메라 놓음)')


if __name__ == '__main__':
    main()
