#!/usr/bin/env python3
"""탑캠 위치 맞추기: 실시간 화면 위에 기준 사진 윤곽(빨강)을 겹쳐 보여주고, 어긋난 양(dx, dy, 회전)을 표시
  셀(policy_node)을 끄고 (카메라를 잡고 있으면 못 엶)
  python3 topcam_align.py                       # 기본: 탑캠 by-id 경로, 기준 config/cell/topcam_ref.jpg
  python3 topcam_align.py --cam /dev/video6 --ref 다른기준.jpg
  키: q 종료 / m 보기 바꾸기 (윤곽 ↔ 반투명) / s 지금 화면 저장 (확인용, 설정은 안 바꿈)
  카메라를 손으로 돌려 dx, dy 가 0 근처·회전 0.5° 안 (글자 초록)이면 맞춰진 것 → 고정하고 q
  기준 사진 = slots_cam.yaml 을 보정한 날(12-14) 화면. 탑캠이 움직이면 칸 판정·정책 입력이 같이 어긋남
"""
import argparse
import os
import time

import cv2
import numpy as np

REF_TOP_SKIP = 150   # 기준 사진 위쪽: 두 팔 (자세가 매번 다름) → 매칭에서 제외 (트레이만 봄)
HERE = os.path.dirname(os.path.abspath(__file__))
DEF_REF = os.path.join(HERE, '..', '..', 'assembly_robot_bringup', 'config', 'cell', 'topcam_ref.jpg')
DEF_CAM = '/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._HCAM01Q_SN0001-video-index0'   # assembly_robot.yaml cam_top
LIVE_TOP_SKIP = 30


def make_sift():
    return cv2.SIFT_create(3000)


def estimate(sift, ref_kp, ref_des, live_gray):
    mask = np.zeros_like(live_gray)
    mask[LIVE_TOP_SKIP:, :] = 255
    kp, des = sift.detectAndCompute(live_gray, mask)
    if des is None or ref_des is None or len(kp) < 10:
        return None
    pairs = cv2.BFMatcher().knnMatch(ref_des, des, k=2)
    good = [p[0] for p in pairs if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]
    if len(good) < 8:
        return None
    p1 = np.float32([ref_kp[m.queryIdx].pt for m in good])
    p2 = np.float32([kp[m.trainIdx].pt for m in good])
    A, inl = cv2.estimateAffinePartial2D(p1, p2, method=cv2.RANSAC, ransacReprojThreshold=3)
    if A is None or int(inl.sum()) < 8:
        return None
    rot = np.degrees(np.arctan2(A[1, 0], A[0, 0]))
    scale = float(np.hypot(A[0, 0], A[1, 0]))
    # 화면 가운데 점이 얼마나 밀렸는지
    c = np.array([320.0, 240.0])
    moved = A[:, :2] @ c + A[:, 2]
    dx, dy = moved - c
    return dict(dx=float(dx), dy=float(dy), rot=float(rot), scale=scale, inliers=int(inl.sum()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cam', default=DEF_CAM)
    ap.add_argument('--ref', default=DEF_REF)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--every', type=float, default=0.3, help='어긋남 계산 주기 (초)')
    a = ap.parse_args()

    ref = cv2.imread(a.ref)
    if ref is None:
        raise SystemExit(f'기준 이미지 못 읽음: {a.ref}')
    ref = cv2.resize(ref, (a.width, a.height))
    ref_gray = cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY)
    ref_edges = cv2.Canny(ref_gray, 60, 150)
    ref_edges[:REF_TOP_SKIP, :] = 0                # 팔 윤곽은 안 그림 (트레이만)
    ref_edges = cv2.dilate(ref_edges, np.ones((2, 2), np.uint8))

    sift = make_sift()
    ref_mask = np.zeros_like(ref_gray)
    ref_mask[REF_TOP_SKIP:, :] = 255
    ref_kp, ref_des = sift.detectAndCompute(ref_gray, ref_mask)

    cap = cv2.VideoCapture(a.cam, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    if not cap.isOpened():
        raise SystemExit(f'카메라 못 엶: {a.cam} (다른 노드가 잡고 있는지 확인)')

    mode = 0          # 0 윤곽, 1 반투명
    last_t = 0.0
    est = None
    while True:
        ok, frame = cap.read()
        if not ok:
            print('프레임 못 읽음')
            time.sleep(0.1)
            continue
        if frame.shape[1] != a.width or frame.shape[0] != a.height:
            frame = cv2.resize(frame, (a.width, a.height))

        now = time.time()
        if now - last_t > a.every:
            est = estimate(sift, ref_kp, ref_des, cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            last_t = now

        if mode == 0:
            view = frame.copy()
            view[ref_edges > 0] = (0, 0, 255)
        else:
            view = cv2.addWeighted(frame, 0.5, ref, 0.5, 0)

        cv2.drawMarker(view, (a.width // 2, a.height // 2), (0, 255, 0), cv2.MARKER_CROSS, 30, 1)
        if est is None:
            text, color = 'match fail (trays visible?)', (0, 0, 255)
        else:
            good = abs(est['dx']) < 3 and abs(est['dy']) < 3 and abs(est['rot']) < 0.3
            color = (0, 200, 0) if good else (0, 0, 255)
            text = 'dx %+5.1f  dy %+5.1f px  rot %+5.2f deg  scale %.3f  n=%d' % (
                est['dx'], est['dy'], est['rot'], est['scale'], est['inliers'])
            # dy < 0: 지금 화면이 기준보다 위로 밀림 = 카메라가 아래(앞)로 숙여짐
        cv2.rectangle(view, (0, a.height - 28), (a.width, a.height), (255, 255, 255), -1)
        cv2.putText(view, text, (8, a.height - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        cv2.imshow('topcam align (q quit, m mode, s save)', view)
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if k == ord('m'):
            mode = 1 - mode
        if k == ord('s'):
            name = time.strftime('topcam_%H%M%S.jpg')
            cv2.imwrite(name, frame)
            print('저장', name)

    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
