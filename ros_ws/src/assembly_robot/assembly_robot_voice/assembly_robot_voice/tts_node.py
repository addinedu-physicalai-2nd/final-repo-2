"""/robot/say 로 들어온 문장을 노트북 스피커로 읽어 준다. (모바일 mobile_robot_voice/tts_node.py 와 같은 코드, 캐시 폴더만 따로)

구독  /robot/say (std_msgs/String)   ← announcer_node ("조립 시작할게요" …)

엔진 (engine 파라미터)
  edge   : edge-tts (Microsoft 신경망 음성, 자연스러움). 인터넷 필요. 처음 한 번 만든 소리는
           ~/.cache/assembly_tts 에 저장해서 다음부터는 인터넷 없이 바로 재생
  espeak : espeak-ng (오프라인, 기계음)
  edge 가 실패하면(인터넷 없음 등) 자동으로 espeak 로 읽는다.

재생기: mpg123 / ffplay / mpv 중 설치된 것 (edge), espeak-ng 는 직접 재생.
같은 문장이 dedup_sec 안에 또 오면 한 번만 읽는다. 읽는 중에 온 문장은 순서대로 기다렸다 읽는다.
5090 마이크가 이 소리를 들어도 호출어("핑키야")가 없어서 명령이 안 됨. 문장에 '멈춰' 를 넣지 말 것 (호출어 없이 받는 유일한 말)
"""
import hashlib
import os
import queue
import shutil
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

CACHE = os.path.expanduser('~/.cache/assembly_tts')
PLAYERS = (['mpg123', '-q'], ['ffplay', '-nodisp', '-autoexit', '-loglevel', 'quiet'], ['mpv', '--no-video', '--really-quiet'])


class TtsNode(Node):
    def __init__(self):
        super().__init__('tts_node')
        p = self.declare_parameter
        self.engine = p('engine', 'edge').value
        self.voice = p('voice', 'ko-KR-SunHiNeural').value       # 여성. 남성: ko-KR-InJoonNeural
        self.rate = p('rate', '+0%').value                        # edge 말 빠르기 (예: +10%)
        self.dedup = p('dedup_sec', 3.0).value
        self.player = next((c for c in PLAYERS if shutil.which(c[0])), None)
        # venv 를 안 켜고 ros2 run 해도 찾도록, 실행 중인 파이썬(venv) 옆도 본다
        here = os.path.join(os.path.dirname(sys.executable), 'edge-tts')
        self.edge = here if os.path.exists(here) else shutil.which('edge-tts')
        self.espeak = shutil.which('espeak-ng')
        os.makedirs(CACHE, exist_ok=True)

        self.q = queue.Queue()
        self.last = {}
        self.create_subscription(String, '/robot/say', self.on_say, 10)
        threading.Thread(target=self.worker, daemon=True).start()

        miss = []
        if self.engine == 'edge' and not self.edge:
            miss.append('edge-tts (pip install edge-tts)')
        if self.engine == 'edge' and not self.player:
            miss.append('재생기 (sudo apt install mpg123)')
        if not self.espeak:
            miss.append('espeak-ng (sudo apt install espeak-ng, 예비용)')
        self.get_logger().info(f'tts_node 시작: {self.engine} / {self.voice}'
                               + (f'  ※ 없음: {", ".join(miss)}' if miss else ''))

    def on_say(self, msg):
        text = msg.data.strip()
        now = time.time()
        if not text or now - self.last.get(text, 0.0) < self.dedup:
            return
        self.last[text] = now
        self.q.put(text)

    def worker(self):
        while True:
            text = self.q.get()
            self.get_logger().info(f'말하기: {text}')
            if not (self.engine == 'edge' and self.say_edge(text)):
                self.say_espeak(text)

    def say_edge(self, text):
        if not (self.edge and self.player):
            return False
        key = hashlib.md5(f'{self.voice}|{self.rate}|{text}'.encode()).hexdigest()
        mp3 = os.path.join(CACHE, key + '.mp3')
        if not os.path.exists(mp3):
            tmp = mp3 + '.tmp.mp3'
            try:
                subprocess.run([self.edge, '--voice', self.voice, f'--rate={self.rate}', '--text', text,
                                '--write-media', tmp], check=True, timeout=15, capture_output=True)
                os.replace(tmp, mp3)
            except (subprocess.SubprocessError, OSError) as e:
                self.get_logger().warn(f'edge-tts 실패 → espeak 로 읽음 ({type(e).__name__})')
                return False
        subprocess.run(self.player + [mp3], timeout=30)
        return True

    def say_espeak(self, text):
        if self.espeak:
            subprocess.run([self.espeak, '-v', 'ko', '-s', '150', text], timeout=30)
        else:
            self.get_logger().error('읽을 엔진이 없습니다 (edge-tts 또는 espeak-ng 설치 필요)')


def main():
    rclpy.init()
    node = TtsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
