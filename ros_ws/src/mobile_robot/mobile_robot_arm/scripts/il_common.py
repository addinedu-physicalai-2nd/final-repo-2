"""모방학습 도구 공용 (LeRobot 없이 import 가능): 카메라 이름 → 장치."""
import glob
import os
import time

CAMS = {'top': 'HCAM01N', 'wrist': 'Innomaker-U20CAM'}          # 이름으로 찾음 (/dev/video 번호는 바뀔 수 있음)


def is_hub_id(p):
    """허깅페이스 Hub 이름인가 ('leeswallow/act_grasp_slot1'). 로컬 경로(/, ~, . 로 시작)는 아님 (12-10)."""
    p = (p or '').strip()
    return p.count('/') == 1 and not p.startswith(('/', '~', '.')) and all(p.split('/'))


def model_ok(p):
    """정책 모델 위치가 쓸 만한가: 로컬 폴더가 있거나 Hub 이름. Hub 은 받을 때 확인 (한 번 받으면 캐시, 시연은 HF_HUB_OFFLINE=1)."""
    return os.path.isdir(os.path.expanduser(p)) or is_hub_id(p)


def cam_path(name):
    """이름에 name 이 들어간 카메라의 영상 장치(index 0) → /dev/videoN. 없으면 None."""
    for d in sorted(glob.glob('/sys/class/video4linux/video*'), key=lambda p: int(p.rsplit('video', 1)[1])):
        try:
            nm = open(os.path.join(d, 'name')).read()
            idx = open(os.path.join(d, 'index')).read().strip()
        except OSError:
            continue
        if name in nm and idx == '0':
            return '/dev/' + os.path.basename(d)
    return None


class Cameras:
    """탑뷰·손목 카메라를 직접 열어 최신 장면을 계속 받아 둠 (녹화·실행이 같은 코드 = 같은 화면 처리).
    read() → {'top': RGB uint8 (480, 640, 3), 'wrist': ...}. 0.5초 넘게 새 장면이 없으면 예외."""
    def __init__(self, width=640, height=480, fps=30):
        import threading
        import cv2
        self.cv2 = cv2
        self.paths = {k: cam_path(v) for k, v in CAMS.items()}
        miss = [k for k, p in self.paths.items() if p is None]
        if miss:
            raise SystemExit(f'카메라를 못 찾음: {miss} (v4l2-ctl --list-devices)')
        self.caps, self.last, self.t = {}, {}, {}
        for k, p in self.paths.items():
            cap = cv2.VideoCapture(int(p.replace('/dev/video', '')), cv2.CAP_V4L2)   # 번호로 엶 (12-18: 경로 이름은 OpenCV 판에 따라 안 열림)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
            if not cap.isOpened():
                raise SystemExit(f'{k} 카메라 열기 실패: {p}')
            self.caps[k] = cap
        self.size = (width, height)
        self.run = True
        self.th = [threading.Thread(target=self._loop, args=(k,), daemon=True) for k in self.caps]
        for t in self.th:
            t.start()
        t_end = time.time() + 5
        while time.time() < t_end and len(self.last) < len(self.caps):
            time.sleep(0.05)
        if len(self.last) < len(self.caps):
            bad = [f'{k}({self.paths[k]})' for k in self.caps if k not in self.last]
            self.close()                                 # 스레드 정리 후 종료 (안 하면 core dump)
            raise SystemExit(f'카메라 영상이 안 옴: {bad} → fuser -v /dev/video* 로 잡고 있는 프로그램 확인, 없으면 USB 뽑았다 꽂기')

    def _loop(self, k):
        while self.run:
            ok, f = self.caps[k].read()
            if ok:
                if (f.shape[1], f.shape[0]) != self.size:
                    f = self.cv2.resize(f, self.size)
                self.last[k], self.t[k] = self.cv2.cvtColor(f, self.cv2.COLOR_BGR2RGB), time.time()
            else:
                time.sleep(0.01)

    def read(self):
        now = time.time()
        old = [k for k in self.caps if now - self.t.get(k, 0) > 0.5]
        if old:
            raise RuntimeError('카메라 끊김: ' + ', '.join(f'{k} {now - self.t.get(k, 0):.2f}s' for k in old))   # 마지막 장면이 얼마나 묵었나
        return {k: self.last[k] for k in self.caps}

    def close(self):
        self.run = False
        for t in self.th:                                # 읽는 스레드가 끝난 뒤에 닫기 (동시에 닫으면 core dump)
            t.join(timeout=1.0)
        for cap in self.caps.values():
            cap.release()
