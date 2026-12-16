"""ROS 없이 웹캠으로 손 든 사람 인식을 확인하는 단독 테스트.

    ros2 run mobile_robot_perception hand_raise_demo --cam 0

화면 표시
  초록 박스 + TARGET : 따라갈 대상
  노란 박스          : 손 든 것으로 확정
  회색 박스          : 그 외
  s=점수  r=최근 1초 동안 손 든 비율
키: q 종료, r 대상 초기화
"""
import argparse
import time

import cv2
from ultralytics import YOLO

from .hand_raise import RaiseTracker, bearing_deg, raise_score, torso_x

GREEN, YELLOW, GRAY = (0, 220, 0), (0, 220, 255), (160, 160, 160)


def main():
    ap = argparse.ArgumentParser(description='손 든 사람 인식 단독 테스트')
    ap.add_argument('--cam', default='0', help='카메라 번호 또는 /dev/videoN')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--model', default='yolo11n-pose.pt', help='yolo11n-pose.pt / yolo11s-pose.pt')
    ap.add_argument('--device', default='0', help='GPU 번호 또는 cpu')
    ap.add_argument('--threshold', type=float, default=0.3,
                    help='손 든 것으로 볼 점수 (손목이 어깨보다 어깨너비×값 만큼 위)')
    ap.add_argument('--hfov', type=float, default=70.0, help='카메라 수평 화각(도)')
    args = ap.parse_args()

    cam = int(args.cam) if args.cam.isdigit() else args.cam
    cap = cv2.VideoCapture(cam, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    if not cap.isOpened():
        raise SystemExit(f'카메라를 열 수 없습니다: {args.cam}')

    model = YOLO(args.model)       # 처음 한 번은 자동 다운로드
    tracker = RaiseTracker()
    fps, t_prev = 0.0, time.time()
    print('q: 종료, r: 대상 초기화')

    while True:
        ok, frame = cap.read()
        if not ok:
            print('프레임을 못 읽었습니다')
            break
        h_img, w_img = frame.shape[:2]
        now = time.time()

        res = model.track(frame, persist=True, tracker='bytetrack.yaml',
                          device=args.device, verbose=False)[0]

        people = []
        if res.boxes is not None and res.boxes.id is not None and res.keypoints is not None:
            ids = res.boxes.id.int().tolist()
            boxes = res.boxes.xyxy.cpu().numpy()
            kps = res.keypoints.xy.cpu().numpy()
            confs = res.keypoints.conf.cpu().numpy()
            for pid, box, kp, cf in zip(ids, boxes, kps, confs):
                s = raise_score(kp, cf, box[3] - box[1])
                people.append((pid, box, kp, cf, s))

        confirmed, target = tracker.update(
            [(pid, s is not None and s > args.threshold) for pid, _, _, _, s in people], now)

        out = res.plot(boxes=False)    # 뼈대만 그림
        for pid, box, kp, cf, s in people:
            x1, y1, x2, y2 = map(int, box)
            if pid == target:
                color, tag = GREEN, 'TARGET'
            elif pid in confirmed:
                color, tag = YELLOW, 'RAISED'
            else:
                color, tag = GRAY, ''
            cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
            score = f'{s:+.2f}' if s is not None else ' n/a'
            cv2.putText(out, f'#{pid} s={score} r={tracker.ratio_of(pid):.1f} {tag}',
                        (x1, max(y1 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            if pid == target:
                tx = torso_x(kp, cf, box)
                ang = bearing_deg(tx, w_img, args.hfov)
                cv2.line(out, (int(tx), y1), (int(tx), y2), GREEN, 1)
                cv2.putText(out, f'bearing {ang:+.1f} deg', (x1, y2 + 18),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, GREEN, 2)

        dt = now - t_prev
        t_prev = now
        fps = 0.9 * fps + 0.1 * (1.0 / dt if dt > 0 else 0)
        cv2.putText(out, f'{fps:.0f} FPS  threshold {args.threshold}', (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.line(out, (w_img // 2, 0), (w_img // 2, h_img), (90, 90, 90), 1)

        cv2.imshow('hand raise test', out)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('r'):
            tracker.reset()

    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
