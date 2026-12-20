"""카메라 영상에서 손 든 사람을 찾아 /person/target 으로 보낸다.

카메라  source=device (기본): 이 노드가 카메라를 직접 읽음 (camera.py, 최신 한 장만 처리)
        source=topic: /camera/image_raw sensor_msgs/Image 구독 (예전 방식, usb_cam)
발행  /camera/image/compressed       sensor_msgs/CompressedImage (source=device 일 때, image_rate Hz, 녹화·확인용, 돌린 뒤 영상)
발행  /person/target                 mobile_robot_interfaces/PersonTarget (프레임마다)
      /person/wrists                 std_msgs/String JSON (프레임마다, 건네기용: 사람마다 손목·어깨 화면 좌표)
      /person/debug_image/compressed sensor_msgs/CompressedImage (debug_rate Hz, 관제·확인용)
서비스 /person/select                 std_srvs/Trigger  새 대상 고르기 시작 (select_window초 동안)
      /person/reset                  std_srvs/Trigger  대상 해제

select_window = 0 이면 항상 새 대상을 고른다 (책상 테스트용).
실제 운용에서는 음성 명령 노드가 /person/select 를 부른 뒤에만 대상을 잡는다.
"""
import json
import math
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from ultralytics import YOLO
from mobile_robot_interfaces.msg import PersonTarget
from mobile_robot_perception.wake import wake_until

from .camera import Camera
from .hand_raise import RaiseTracker, bearing_deg, raise_score, torso_x

GREEN, YELLOW, GRAY = (0, 220, 0), (0, 220, 255), (160, 160, 160)


def image_to_bgr(msg):
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
    if msg.encoding in ('yuv422_yuy2', 'yuyv'):
        img = buf.reshape(msg.height, msg.step // 2, 2)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUY2)
    raise ValueError(f'지원하지 않는 인코딩: {msg.encoding}')


def wrists_json(people, w_img, h_img, now):
    """건네기용: 사람마다 박스·어깨·손목 화면 좌표. 신뢰도 낮은 점은 c 로 거른다 (받는 쪽에서)."""
    out = []
    for pid, box, kp, cf, _ in people:
        pts = {}
        for name, i in (('ls', 5), ('rs', 6), ('le', 7), ('re', 8), ('lw', 9), ('rw', 10), ('lh', 11), ('rh', 12)):
            pts[name] = [round(float(kp[i][0]), 1), round(float(kp[i][1]), 1), round(float(cf[i]), 2)]
        out.append({'id': int(pid), 'box': [round(float(v), 1) for v in box], **pts})
    return {'t': now, 'w': w_img, 'h': h_img, 'people': out}


_DIAG = []


def diag(line, name='perception'):
    """주기적인 숫자는 ~/robot_logs/YYYYMMDD/<name>.log 로 (mobile_robot_common.diag 와 같은 형식). 카메라마다 이름을 달리."""
    import logging
    import os
    if not _DIAG:
        d = os.path.expanduser(time.strftime('~/robot_logs/%Y%m%d'))
        os.makedirs(d, exist_ok=True)
        lg = logging.getLogger('diag.' + name)
        h = logging.FileHandler(os.path.join(d, name + '.log'), encoding='utf-8')
        h.setFormatter(logging.Formatter('%(asctime)s %(message)s', '%H:%M:%S'))
        lg.addHandler(h)
        lg.setLevel(logging.INFO)
        lg.propagate = False
        _DIAG.append(lg)
    _DIAG[0].info(line)


class RaisedHandNode(Node):
    def __init__(self):
        super().__init__('raised_hand_node')
        p = self.declare_parameter
        self.threshold = p('threshold', 0.3).value
        self.hfov = p('hfov_deg', 70.0).value
        self.device = p('device', '0').value
        self.rotate180 = p('rotate180', False).value   # 카메라를 거꾸로 달았으면 (로봇 몸 아래 Lenovo 카메라)
        self.select_window = p('select_window', 0.0).value
        debug_rate = p('debug_rate', 5.0).value
        self.diag_name = p('diag_name', 'perception').value      # 카메라가 둘이면 숫자 파일도 따로
        # 쉬기: active_topic(예: /mission/state)이 idle_states 중 하나면 초당 idle_rate 장만 인식 (카메라는 열어 둠:
        # 닫았다 열면 노출이 자리 잡는 데 1~2초 걸려 손 찾기 시간이 줄어듦). '' 이면 항상 전부 인식
        self.active_topic = p('active_topic', '').value
        self.idle_states = set(p('idle_states', ['IDLE']).value)
        self.idle_period = 1.0 / max(p('idle_rate', 1.0).value, 0.1)
        # start_active: 상태를 받기 전 처음 값. 앞 카메라는 임무가 없어도(arm:=false) 이리 와를 해야 해서 true (D41)
        self.active = bool(p('start_active', not self.active_topic).value)
        self.active_t = 0.0                            # 쉬기↔전부 바뀐 시각 (인식 장수를 새로 셈)
        # 깨우기 (12-14): wake_topic 에 "start …" 가 오면 상태와 상관없이 전부 인식, "stop" 까지 (최대 WAKE_MAX_SEC)
        self.wake_topic = p('wake_topic', '').value
        # 다가가기 중 깨우기 (12-19): follow_topic(/follow/state) 이 다가가는 중이면 전부 인식. 이리 와는 임무가 아니라
        # /mission/state 는 IDLE 그대로 → 대기(IDLE)에 쉬게 하려면 이리 와 (고르기 select_window·다가가기) 동안은 깨워야 함
        self.follow_topic = p('follow_topic', '').value
        self.following = False
        self.wake_t = 0.0
        self.last_proc = 0.0
        # 카메라 넘겨주기 (D41): release_topic(Bool) 이 true 인 동안 장치를 놓아 USB 대역폭을 비움 (정책 노드가 위·손목 카메라를 씀).
        # 보내는 쪽이 없어지면(정책 노드가 꺼짐) 다시 엶. '' 이면 안 씀
        self.release_topic = p('release_topic', '').value
        self.release_want = False
        model = p('model', 'yolo11n-pose.pt').value

        self.get_logger().info(f'YOLO 모델 불러오는 중: {model}')
        self.model = YOLO(model)
        self.tracker = RaiseTracker(window=p('window', 1.0).value,
                                    ratio=p('ratio', 0.7).value)
        self.select_until = 0.0
        self.debug_period = 1.0 / debug_rate if debug_rate > 0 else math.inf
        self.last_debug = 0.0
        self.fps = 0.0
        self.last_t = time.time()

        self.pub = self.create_publisher(PersonTarget, '/person/target', 10)
        self.pub_wr = self.create_publisher(String, '/person/wrists', 10)
        self.pub_dbg = self.create_publisher(CompressedImage, '/person/debug_image/compressed', 1)
        self.source = p('source', 'topic').value
        self.cam = None
        if self.source == 'device':
            self.pub_img = self.create_publisher(CompressedImage, '/camera/image/compressed', 1)
            self.image_period = 1.0 / max(p('image_rate', 15.0).value, 0.1)
            self.last_img = 0.0
            # 카메라는 이름으로 찾음 (camera_name, 선택: camera_serial). video_device 를 주면 그 경로를 먼저 (camera.py)
            self.cam = Camera(p('video_device', '').value, rotate180=self.rotate180, log=self.get_logger().info,
                              name=p('camera_name', '').value, serial=p('camera_serial', '').value)
            threading.Thread(target=self.infer_loop, daemon=True).start()
        else:
            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        if self.active_topic:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(String, self.active_topic, self.on_active, latched)
        if self.wake_topic:
            self.create_subscription(String, self.wake_topic, self.on_wake, 10)
        if self.follow_topic:
            self.create_subscription(String, self.follow_topic, self.on_follow, 10)
        if self.release_topic and self.cam is not None:
            from std_msgs.msg import Bool
            latched_b = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Bool, self.release_topic, self.on_release, latched_b)
            self.create_timer(1.0, self.check_release)
        self.create_service(Trigger, '/person/select', self.on_select)
        self.create_service(Trigger, '/person/reset', self.on_reset)
        self.get_logger().info(f'준비 완료 (카메라: {self.source})')
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        # '카메라 준비'는 event_console 의 준비 점검이 /person/wrists 를 보고 찍음 (켜자마자 보낸 한 줄은 놓칠 수 있었음)

    def on_release(self, m):
        self.release_want = bool(m.data)
        self.check_release()

    def check_release(self):
        """원하는 상태(놓기/열기)와 카메라 상태가 다르면 맞춤. 열기는 1~2초 걸려 따로 스레드 (실패하면 1초 뒤 다시).
        놓은 동안은 /person/wrists 로 1초마다 paused=true 를 보냄: 노드는 살아 있고 '일부러 놓음'이라는 표시
        (사건 콘솔이 '신호 끊김'으로 오해하지 않게, 임무는 paused 면 손 카메라가 아직 준비 안 된 것으로)."""
        if self.cam.paused:
            self.pub_wr.publish(String(data=json.dumps({'t': time.time(), 'w': 640, 'h': 480, 'people': [], 'paused': True})))
        want = self.release_want and self.count_publishers(self.release_topic) > 0
        if want and not self.cam.paused:
            self.get_logger().info(f'손 카메라 놓음 ← {self.release_topic} (다른 카메라가 USB 를 씀)')
            threading.Thread(target=self.cam.pause, daemon=True).start()
        elif not want and self.cam.paused and not getattr(self, 'resuming', False):
            self.resuming = True

            def go():
                try:
                    if self.cam.resume():
                        self.get_logger().info('손 카메라 다시 엶')
                        self.resume_fails = 0
                    else:                                  # 화면에 보이게 (경고 이상만 콘솔에 뜸): 대개 허브에 영상이 이미 2대
                        self.resume_fails = getattr(self, 'resume_fails', 0) + 1
                        if self.resume_fails >= 3:
                            self.get_logger().warn('손 카메라를 다시 못 엶 (영상이 안 옴) → 위·손목 카메라를 쥔 프로그램 확인 '
                                                   '(il_cam·il_run 등, fuser -v /dev/video*). 허브에는 영상 2대까지',
                                                   throttle_duration_sec=15.0)
                finally:
                    self.resuming = False
            threading.Thread(target=go, daemon=True).start()

    def on_active(self, m):
        active = m.data not in self.idle_states
        if active != self.active:
            self.get_logger().info(f'인식 {"전부" if active else f"쉬기 (초당 {1 / self.idle_period:.0f}장)"} ← {self.active_topic} {m.data}')
        self.active = active
        if active != getattr(self, '_active_prev', None):
            self.active_t, self._active_prev = time.time(), active

    def on_wake(self, m):
        before = self.busy()
        self.wake_t = wake_until(m.data, time.time(), self.wake_t)
        if self.busy() != before:
            self.active_t = time.time()
            self.get_logger().info(f'인식 {"전부" if self.busy() else "원래대로"} ← {self.wake_topic} {m.data}')

    def on_follow(self, m):
        kind = m.data.split(' ')[0]
        following = kind not in ('', 'OFF', 'DONE', 'NOT_FOUND', 'LOST', 'ARM_BUSY')
        if following != self.following:
            self.get_logger().info(f'이리 와 {"다가가는 중 → 전부 인식" if following else "끝"} ← {self.follow_topic} {m.data}')
            self.active_t = time.time()
        self.following = following

    def busy(self):
        """전부 인식할 때: 임무 중이거나, 깨우기(보정·녹화) 중, 이리 와 (손 든 사람 고르는 동안·다가가는 동안)."""
        now = time.time()
        return (self.active or now < self.wake_t or self.following
                or (self.select_window > 0 and now < self.select_until))

    def selecting(self, now):
        return self.select_window <= 0 or now < self.select_until

    def on_select(self, req, res):
        self.tracker.reset()
        self.select_until = time.time() + self.select_window
        res.success = True
        res.message = f'{self.select_window:.0f}초 동안 손 든 사람을 찾습니다'
        return res

    def on_reset(self, req, res):
        self.tracker.reset()
        self.select_until = 0.0
        res.success = True
        res.message = '대상 해제'
        return res

    def on_image(self, msg):
        try:
            frame = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        if self.rotate180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        self.process(frame, msg.header)

    def infer_loop(self):
        """카메라 직접 읽기: 최신 한 장을 가져와 인식. 밀린 장은 카메라 쪽에서 이미 버려짐."""
        n, t_log, drop0 = 0, time.time(), 0
        while rclpy.ok() and self.cam is not None:
            got = self.cam.buf.get(timeout=1.0)
            settling = time.time() - self.cam.changed_t < 3.0     # 놓거나 다시 연 직후 (다시 열기·노출 맞추기 1~2초)
            if got is None:
                if not self.cam.paused and not settling:   # 일부러 놓은 동안·다시 여는 중은 경고 안 함
                    self.get_logger().warn('카메라 영상이 1초 넘게 안 옴', throttle_duration_sec=5.0)
                continue
            frame, stamp, _ = got
            if not self.busy() and time.time() - self.last_proc < self.idle_period:
                continue                               # 쉬는 중: 카메라만 읽고 버림
            self.last_proc = time.time()
            header = Header()
            header.frame_id = 'front_camera'
            header.stamp.sec = int(stamp)
            header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
            try:
                self.process(frame, header, stamp)
            except Exception as e:                  # 한 장 실패로 노드가 죽지 않게
                if not rclpy.ok():                    # 끄는 중 (Ctrl+C): 오류 아님
                    return
                self.get_logger().error(f'인식 실패: {e!r}', throttle_duration_sec=5.0)
            n += 1
            if max(self.cam.changed_t, self.active_t) > t_log:   # 10초 안에 놓음·다시 엶·쉬기 바뀜 → 장수가 섞임, 새로 셈
                n, t_log, drop0 = 0, time.time(), self.cam.buf.dropped
            if time.time() - t_log >= 10.0:
                dt = time.time() - t_log
                line = f'인식 {n / dt:.1f}장/s, 못 따라가 버린 장 {self.cam.buf.dropped - drop0}'
                diag(line + ('' if self.busy() else ' (쉬는 중)'), self.diag_name)   # 10초마다 숫자는 파일로만
                if self.busy() and n / dt < 8.0:                      # 느려졌을 때만 터미널에 (손 찾기·건네기가 늦어짐)
                    self.get_logger().warn(f'카메라 인식이 느려짐: {line}', throttle_duration_sec=30.0)
                n, t_log, drop0 = 0, time.time(), self.cam.buf.dropped

    def process(self, frame, header, stamp=None):
        now = time.time()
        h_img, w_img = frame.shape[:2]

        res = self.model.track(frame, persist=True, tracker='bytetrack.yaml',
                               device=self.device, verbose=False)[0]
        people = []
        if res.boxes is not None and res.boxes.id is not None and res.keypoints is not None:
            for pid, box, kp, cf in zip(res.boxes.id.int().tolist(),
                                        res.boxes.xyxy.cpu().numpy(),
                                        res.keypoints.xy.cpu().numpy(),
                                        res.keypoints.conf.cpu().numpy()):
                people.append((pid, box, kp, cf, raise_score(kp, cf, box[3] - box[1])))

        selecting = self.selecting(now)
        confirmed, target = self.tracker.update(
            [(pid, s is not None and s > self.threshold) for pid, _, _, _, s in people],
            now, allow_new=selecting)

        out = PersonTarget()
        out.header = header
        out.raised_ids = sorted(confirmed)
        out.selecting = selecting
        out.track_id = -1
        for pid, box, kp, cf, s in people:
            if pid == target:
                out.found = True
                out.track_id = pid
                out.bearing = math.radians(bearing_deg(torso_x(kp, cf, box), w_img, self.hfov))
                out.raise_score = float(s) if s is not None else 0.0
                out.box_height = float(box[3] - box[1])
        self.pub.publish(out)
        wj = wrists_json(people, w_img, h_img, now)
        if stamp is not None:
            wj['stamp'] = stamp                     # 찍힌 시각 (지연 = t - stamp)
        self.pub_wr.publish(String(data=json.dumps(wj)))
        if self.cam is not None and now - self.last_img >= self.image_period:
            self.last_img = now
            ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                m = CompressedImage()
                m.header = header
                m.format = 'jpeg'
                m.data = jpg.tobytes()
                self.pub_img.publish(m)

        dt = now - self.last_t
        self.last_t = now
        self.fps = 0.9 * self.fps + 0.1 * (1.0 / dt if dt > 0 else 0)
        if now - self.last_debug >= self.debug_period and self.pub_dbg.get_subscription_count() > 0:
            self.last_debug = now
            self.publish_debug(header, res, people, confirmed, target, w_img, h_img, selecting)

    def publish_debug(self, header, res, people, confirmed, target, w_img, h_img, selecting):
        img = res.plot(boxes=False)
        for pid, box, kp, cf, s in people:
            x1, y1, x2, y2 = map(int, box)
            color = GREEN if pid == target else YELLOW if pid in confirmed else GRAY
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            sc = f'{s:+.2f}' if s is not None else ' n/a'
            cv2.putText(img, f'#{pid} s={sc} r={self.tracker.ratio_of(pid):.1f}',
                        (x1, max(y1 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            if pid == target:
                tx = torso_x(kp, cf, box)
                cv2.line(img, (int(tx), y1), (int(tx), y2), GREEN, 1)
                cv2.putText(img, f'TARGET {bearing_deg(tx, w_img, self.hfov):+.1f} deg',
                            (x1, y2 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, GREEN, 2)
        state = 'SELECTING' if selecting else 'LOCKED' if target is not None else 'IDLE'
        cv2.putText(img, f'{self.fps:.0f} FPS  {state}', (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            m = CompressedImage()
            m.header = header
            m.format = 'jpeg'
            m.data = jpg.tobytes()
            self.pub_dbg.publish(m)


def main():
    rclpy.init()
    node = RaisedHandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cam is not None:
            node.cam.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
