"""카메라를 인식 노드 안에서 직접 읽는다 (2026-12-01).

왜: usb_cam 이 원본 영상(0.9MB/장)을 ROS 로 뿌리면, 파이썬 구독 노드들이 초당 1~16장만 받았다
    (인식·녹화 노드가 매초 똑같은 수 → 보내는 구간이 병목). 같은 카메라를 OpenCV 로 직접 읽으면 27~29장.
어떻게: 읽기 스레드가 계속 읽으며 '가장 최신 한 장'만 들고 있고, 인식은 끝날 때마다 그 최신 장을 가져간다.
        처리 못 한 이전 장은 버린다 → 지연이 쌓이지 않는다.

카메라 찾기 (2026-12-04, docs/ENGINEERING_LOG D12-21): 경로(/dev/videoN, by-id) 대신 **이름으로** 찾는다.
    /dev/videoN 번호는 꽂는 순서로 바뀌고, by-id 는 일련번호가 들어가 다른 노트북에선 없다.
    RealSense 드라이버의 serial_no 처럼 켤 때 /sys/class/video4linux 에서 이름(+선택: 일련번호)으로 찾고,
    영상 노드(index 0)만, 흑백 IR 카메라는 빼고, 못 찾으면 '찾은 카메라 목록'을 보여 주고 멈춘다.
    udev 별칭(scripts/99-robot-cam.rules)은 이제 선택 사항. video_device 를 직접 주면 그걸 먼저 쓴다.
"""
import glob
import os
import subprocess
import threading
import time

import cv2

SYSFS = '/sys/class/video4linux'


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ''


def list_cameras(sysfs=SYSFS):
    """연결된 영상 장치 목록 [{'dev','name','index','vendor','serial'}] (영상·메타데이터 노드 모두)."""
    out = []
    for d in sorted(glob.glob(os.path.join(sysfs, 'video*')), key=lambda p: int(''.join(c for c in os.path.basename(p) if c.isdigit()) or 0)):
        usb = os.path.dirname(os.path.realpath(os.path.join(d, 'device')))    # USB 인터페이스의 부모 = USB 장치
        idx = _read(os.path.join(d, 'index'))
        out.append({'dev': '/dev/' + os.path.basename(d), 'name': _read(os.path.join(d, 'name')),
                    'index': int(idx) if idx.isdigit() else 0,
                    'vendor': _read(os.path.join(usb, 'idVendor')), 'serial': _read(os.path.join(usb, 'serial'))})
    return out


def is_ir(name):
    """얼굴 인식 노트북의 흑백 IR 카메라 이름 ('Integrated IR Camera' 등)."""
    return ' ir ' in f' {name.lower().replace(":", " ")} '


def find_cameras(name, serial='', sysfs=SYSFS):
    """이름(일부, 대소문자 무시)과 맞는 카메라의 영상 노드 경로들. IR·메타데이터(index≠0) 노드는 뺌."""
    return [c['dev'] for c in list_cameras(sysfs)
            if c['index'] == 0 and name.lower() in c['name'].lower() and not is_ir(c['name'])
            and (not serial or serial == c['serial'])]


def describe(sysfs=SYSFS):
    cams = [c for c in list_cameras(sysfs) if c['index'] == 0]
    return ', '.join(f"{c['dev']} \"{c['name']}\"" + (f" (일련번호 {c['serial']})" if c['serial'] else '')
                     for c in cams) or '없음'


def resolve(video_device='', name='', serial='', wait=5.0, sysfs=SYSFS, sleep=time.sleep):
    """열어 볼 경로 후보들. video_device 를 주면 그것만. 이름으로 찾을 땐 USB 가 늦게 잡힐 수 있어 wait 초까지 다시 봄.
    못 찾으면 RuntimeError (다른 카메라로 대신 열지 않음: 손 카메라 자리에 노트북 카메라가 조용히 들어가면 안 됨)."""
    if video_device:
        if video_device.startswith('/dev/') and not os.path.exists(video_device):
            raise RuntimeError(f'카메라 {video_device} 가 없음: USB 가 빠졌거나 인식이 안 됨. 찾은 카메라: {describe(sysfs)}')
        return [video_device]
    if not name:
        raise RuntimeError('camera_name 또는 video_device 를 주세요')
    t_end = time.time() + wait
    while True:
        found = find_cameras(name, serial, sysfs)
        if found or time.time() >= t_end:
            break
        sleep(0.5)
    if not found:
        raise RuntimeError(f'카메라 "{name}"' + (f' (일련번호 {serial})' if serial else '')
                           + f' 를 못 찾음: USB 가 빠졌거나 인식이 안 됨. 찾은 카메라: {describe(sysfs)}')
    return found


def looks_gray(frame):
    """흑백 영상(IR 카메라, 가려진 카메라)인가: 세 채널이 거의 같음."""
    if frame is None or frame.ndim < 3 or frame.shape[2] < 3:
        return True
    s = frame[::8, ::8].astype('int16')
    return float(abs(s[:, :, 0] - s[:, :, 1]).mean() + abs(s[:, :, 1] - s[:, :, 2]).mean()) < 1.0


def disable_dynamic_framerate(dev, log=print):
    """어두우면 카메라가 스스로 초당 장수를 줄이는 기능을 끈다 (커널 따라 이름이 다름). 실패해도 계속."""
    for ctrl in ('exposure_dynamic_framerate', 'exposure_auto_priority'):
        try:
            r = subprocess.run(['v4l2-ctl', '-d', dev, '-c', f'{ctrl}=0'], capture_output=True, timeout=3)
            if r.returncode == 0:
                log(f'카메라: {ctrl}=0 (어두워도 장수 유지)')
                return True
        except (OSError, subprocess.TimeoutExpired):
            return False
    return False


class LatestFrame:
    """가장 최신 한 장만 보관 (테스트 가능). put 은 덮어쓰기, get 은 새 장이 올 때까지 기다림."""

    def __init__(self):
        self.cond = threading.Condition()
        self.frame, self.stamp, self.seq, self.taken = None, 0.0, 0, 0
        self.dropped = 0

    def put(self, frame, stamp):
        with self.cond:
            if self.frame is not None and self.seq != self.taken:
                self.dropped += 1                   # 인식이 못 가져간 장 = 버림
            self.frame, self.stamp = frame, stamp
            self.seq += 1
            self.cond.notify_all()

    def get(self, timeout=1.0):
        """(frame, stamp, seq) 새 장, 시간 안에 안 오면 None."""
        with self.cond:
            last = self.taken
            if not self.cond.wait_for(lambda: self.seq != last, timeout):
                return None
            self.taken = self.seq
            return self.frame, self.stamp, self.seq


class Camera:
    """video_device(경로) 또는 name(이름 일부, 선택: serial)로 연다. 켤 때 연 장치를 로그에 남김.
    실행 중 reconnect_sec 동안 읽기가 계속 실패하면(USB 가 빠졌다 꽂힘 등) 같은 이름으로 다시 찾아 연다."""

    def __init__(self, dev='', width=640, height=480, fps=30, rotate180=False, log=print,
                 name='', serial='', wait=5.0, reconnect_sec=2.0):
        self.rotate180, self.log = rotate180, log
        self.want = dict(video_device=dev, name=name, serial=serial)
        self.size = (width, height, fps)
        self.reconnect_sec = reconnect_sec
        self.buf = LatestFrame()
        self.running = True
        self.paused = False                           # pause(): 장치를 놓아 USB 대역폭을 비움 (D41)
        self.changed_t = 0.0                          # 놓거나 다시 연 시각 (그 직후 '영상 안 옴'·'느려짐' 경고는 정상이라 안 띄움)
        self.cap_lock = threading.Lock()
        self.cap, self.dev = self._open(resolve(dev, name, serial, wait))
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _open(self, candidates):
        """후보를 차례로 열어 컬러 영상이 나오는 첫 장치 (흑백 IR 은 건너뜀)."""
        width, height, fps = self.size
        why = []
        for dev in candidates:
            disable_dynamic_framerate(dev, self.log)
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))   # 두 카메라 USB 대역폭: 압축 영상으로
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not cap.isOpened():
                why.append(f'{dev}: 못 엶 (다른 프로그램이 쓰는 중이거나 video 그룹 권한)')
                cap.release()
                continue
            frame, t_end = None, time.time() + 2.0
            while frame is None and time.time() < t_end:
                ok, f = cap.read()
                frame = f if ok else None
            if frame is None:
                why.append(f'{dev}: 열렸지만 영상이 안 옴')
                cap.release()
                continue
            if self.want['name'] and looks_gray(frame):
                why.append(f'{dev}: 흑백 영상 (IR 카메라이거나 렌즈가 가려짐)')
                cap.release()
                continue
            name = next((c['name'] for c in list_cameras() if c['dev'] == dev), '')
            self.log(f'카메라 열림: {dev}' + (f' "{name}"' if name else '')
                     + f' {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}'
                     + f' {cap.get(cv2.CAP_PROP_FPS):.0f}fps 요청, 180°={self.rotate180}')
            return cap, dev
        raise RuntimeError('카메라를 못 엶: ' + '; '.join(why))

    def _reconnect(self):
        with self.cap_lock:
            if self.paused:
                return False
            return self._reconnect_locked()

    def _reconnect_locked(self):
        try:
            self.cap.release()
            self.cap, self.dev = self._open(resolve(**self.want, wait=0.0))
            self.log(f'카메라 다시 연결됨: {self.dev}')
            return True
        except RuntimeError as e:
            self.log(f'카메라 다시 연결 실패: {e}')
            return False

    def pause(self):
        """영상을 끊고 장치를 놓음 = USB 대역폭이 풀림 (열어만 두면 대역폭이 잡힌 채). 다른 카메라가 쓸 단계에 (D41)."""
        with self.cap_lock:
            if self.paused:
                return
            self.paused = True
            self.changed_t = time.time()
            self.cap.release()
        self.log(f'카메라 놓음 (USB 비움): {self.dev}')

    def resume(self):
        """다시 엶 (켜진 뒤 노출이 자리 잡는 데 1~2초). 실패하면 False (다음에 다시)."""
        with self.cap_lock:
            if not self.paused:
                return True
            try:
                self.cap, self.dev = self._open(resolve(**self.want, wait=1.0))
            except RuntimeError as e:
                self.log(f'카메라 다시 열기 실패: {e}')
                return False
            self.paused = False
            self.changed_t = time.time()
        self.log(f'카메라 다시 엶: {self.dev}')
        return True

    def _loop(self):
        fails, t_fail = 0, None
        while self.running:
            if self.paused:
                time.sleep(0.05)
                continue
            with self.cap_lock:
                if self.paused:
                    continue
                ok, frame = self.cap.read()
            stamp = time.time()                     # 찍힌 시각 (인식 끝난 시각이 아니라)
            if not ok:
                fails += 1
                t_fail = t_fail or stamp
                if fails % 30 == 1:
                    self.log(f'카메라 {self.dev} 읽기 실패 ({fails}번)')
                if stamp - t_fail > self.reconnect_sec and not self.paused and self._reconnect():
                    fails, t_fail = 0, None
                    continue
                if stamp - t_fail > self.reconnect_sec:
                    t_fail = stamp                  # 다음 시도는 reconnect_sec 뒤에
                time.sleep(0.05)
                continue
            fails, t_fail = 0, None
            if self.rotate180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            self.buf.put(frame, stamp)

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()
