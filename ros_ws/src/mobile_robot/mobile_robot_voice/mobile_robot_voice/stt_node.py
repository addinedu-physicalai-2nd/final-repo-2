"""마이크로 들은 한국어를 텍스트로 바꾼다.

/voice/text     : 들린 문장 전부 (디버깅용)
/voice/command  : 호출어("핑키야")를 들은 명령만, 호출어는 뗀 문장

마이크 고르기: mic_name(이름 일부, 예: "MATA") 이 있으면 이름으로, 없으면 mic_device 번호로.
번호는 USB 장치를 뺐다 꽂으면 바뀌므로 mic_name 을 쓰는 게 안전하다.
마이크가 없거나 중간에 빠지면 죽지 않고 3초마다 다시 찾는다.
"""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .stt_core import DEFAULT_PROMPT, MicLost, Recorder, Transcriber, WakeGate, find_mic, refresh_devices


class SttNode(Node):
    def __init__(self):
        super().__init__('stt_node')
        p = self.declare_parameter
        model = p('model', 'small').value
        device = p('device', 'cpu').value
        self.require_wake = p('require_wake', True).value
        wake_window = p('wake_window', 5.0).value
        self.mic = p('mic_device', -1).value
        self.mic_name = p('mic_name', '').value
        prompt = p('prompt', DEFAULT_PROMPT).value
        self.rec_args = dict(start_ratio=p('start_ratio', 3.0).value,
                             silence_sec=p('silence_sec', 0.8).value,
                             max_sec=p('max_sec', 8.0).value)

        self.pub_text = self.create_publisher(String, '/voice/text', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.pub_cmd = self.create_publisher(String, '/voice/command', 10)
        from std_msgs.msg import Bool
        self.Bool = Bool
        self.pub_busy = self.create_publisher(Bool, '/voice/busy', 10)   # 받아 적는 동안 true (GPU 를 씀, 정책 멈춤 원인 기록용 12-09)
        self.gate = WakeGate(window=wake_window)

        self.get_logger().info(f'Whisper 모델 불러오는 중: {model}')
        self.stt = Transcriber(model=model, device=device, prompt=prompt)
        self.rec = None
        self._last_warn = None

        self._stop = threading.Event()
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _warn(self, msg):
        if msg != self._last_warn:                # 같은 경고는 한 번만
            self.get_logger().warn(msg)
            self._last_warn = msg

    def _open(self):
        """마이크를 연다. 실패하면 False (3초 뒤 다시)."""
        refresh_devices()
        if self.mic_name:
            dev = find_mic(self.mic_name)
            if dev is None:
                self._warn(f'마이크 "{self.mic_name}" 를 찾는 중... (꽂혀 있는지, 수신기 전원 확인)')
                return False
        else:
            dev = None if self.mic < 0 else self.mic
        try:
            self.rec = Recorder(device=dev, **self.rec_args)
            th = self.rec.calibrate()
        except Exception as e:
            self._warn(f'마이크 {dev} 를 열 수 없음: {e}  (mic_name 으로 이름 지정 권장)')
            if self.rec is not None:
                self.rec.close()
            self.rec = None
            return False
        self._last_warn = None
        self.get_logger().info(f'마이크 {dev} 연결. 시작 기준 RMS = {th:.4f}. 듣는 중...')
        self.event('🎤', '듣는 중 ("핑키야, …")')
        return True

    def event(self, icon, text):
        """터미널 한 줄 사건 (event_console 이 찍음)."""
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': self.get_name()},
                                                      ensure_ascii=False)))

    def _loop(self):
        while not self._stop.is_set():
            if self.rec is None and not self._open():
                time.sleep(3.0)
                continue
            try:
                audio = self.rec.listen(stop=self._stop.is_set)
            except MicLost:
                self.get_logger().info('마이크가 끊겼습니다. 다시 찾는 중...')
                self.event('⚠️', '마이크가 끊김 → 다시 찾는 중')
                self.rec.close()
                self.rec = None
                continue
            if audio is None:
                break
            self.pub_busy.publish(self.Bool(data=True))
            try:
                text = self.stt(audio)
            finally:
                self.pub_busy.publish(self.Bool(data=False))
            if not text:
                continue
            self.pub_text.publish(String(data=text))
            cmd = self.gate.feed(text) if self.require_wake else text
            if cmd:
                self.get_logger().info(f'명령: {cmd}')
                self.pub_cmd.publish(String(data=cmd))
            elif self.gate.armed:
                self.get_logger().info(f'호출됨: {text}')
            else:
                self.get_logger().info(f'무시 (호출어 없음): {text}')

    def destroy_node(self):
        self._stop.set()
        self._th.join(timeout=2.0)
        if self.rec is not None:
            self.rec.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = SttNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
