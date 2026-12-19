"""음성 명령으로 OMX 받침 트레이 동작을 부른다. 실제 팔 제어는 arm_server.py (LeRobot venv) 가 한다.

구독  /voice/command (std_msgs/String)   ← (12-19 노트북 음성 없음, listen_voice 기본 끔) "받쳐줘" / "됐어" / "멈춰"
발행  /arm/state     (std_msgs/String)   idle / moving_support / supporting / moving_done / stopped / error / offline
      /robot/say     (std_msgs/String)   명령을 못 받을 때 작업자에게 알릴 말 (서비스·음성 둘 다)
서비스 /arm/support, /arm/done, /arm/stop (std_srvs/Trigger)  ← 나중에 명령 해석 노드가 부를 곳

파라미터
  listen_voice (false) /voice/command 를 직접 듣는다. 기본은 끔: mobile_robot_voice command_node 가 서비스로 부른다
                       (command_node 없이 팔만 음성으로 시험할 때만 true. 둘 다 켜면 명령이 두 번 들어감)
  host, port           arm_server 주소 (기본 127.0.0.1:5577)
"""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .arm_client import send, to_arm_cmd

# 명령을 거절당했을 때 상태별로 알릴 말
SAY = {
    'moving_support': '트레이를 꺼내는 중이에요. 잠시만요.',
    'moving_done': '트레이를 돌려놓는 중이에요. 잠시만요.',
    'supporting': '이미 트레이를 받치고 있어요.',
    'idle': '지금은 받치고 있는 트레이가 없어요.',
    'offline': '팔이 준비되지 않았어요.',
    'holding': '지금 공구를 들고 있어요.',
    'moving_run': '팔이 움직이는 중이에요. 잠시만요.',
    'tracking': '지금 공구를 건네는 중이에요.',
}


def arm_event(prev, state):
    """팔 상태 변화 중 사람이 알아야 할 것만 (icon, text) (테스트 가능)."""
    if state == 'error':
        return '❌', '팔 오류로 멈춤'
    if prev in (None, '', 'offline') and state in ('holding', 'stopped'):
        return '⚠️', '팔이 home 이 아닌 자세로 연결됨 → "핑키야, 제자리로 가"'
    return None                                   # '팔 연결됨'은 event_console 의 준비 점검이 /arm/state 를 보고 찍음


class ArmBridge(Node):
    def __init__(self):
        super().__init__('arm_bridge')
        p = self.declare_parameter
        self.host = p('host', '127.0.0.1').value
        self.port = int(p('port', 5577).value)
        listen = bool(p('listen_voice', False).value)

        self.pub = self.create_publisher(String, '/arm/state', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        for name in ('support', 'done', 'stop'):
            self.create_service(Trigger, f'/arm/{name}', self._srv(name))
        if listen:
            self.create_subscription(String, '/voice/command', self.on_voice, 10)
        self.create_timer(0.1, self.poll)          # mux·다가가기가 팔 상태를 늦게 알지 않게 (예전 0.5초)
        self.last = None
        self.off_since, self.off_told = None, False
        self.get_logger().info(f'arm_bridge 시작 (arm_server {self.host}:{self.port}, 음성 {"켬" if listen else "끔"})')

    def call(self, cmd):
        r = send(cmd, self.host, self.port)
        # rclpy 로거는 한 줄(호출 위치)에서 info/warn 을 섞어 쓰면 ValueError 가 나서 줄을 나눈다
        if r['ok']:
            self.get_logger().info(f'{cmd} → OK [{r["state"]}] {r["msg"]}')
        else:
            self.get_logger().warn(f'{cmd} → 거절 [{r["state"]}] {r["msg"]}')
            self.pub_say.publish(String(data=SAY.get(r['state'], '지금은 할 수 없어요.')))
        return r

    def event(self, icon, text):
        """터미널 한 줄 사건 (event_console 이 찍음)."""
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': self.get_name()},
                                                      ensure_ascii=False)))

    def _srv(self, cmd):
        def cb(req, res):
            r = self.call(cmd)
            res.success, res.message = r['ok'], f'{r["state"]} {r["msg"]}'.strip()
            return res
        return cb

    def on_voice(self, msg):
        cmd = to_arm_cmd(msg.data)
        if cmd:
            self.get_logger().info(f'음성 "{msg.data}" → {cmd}')
            self.call(cmd)

    def poll(self):
        state = send('status', self.host, self.port, timeout=0.3)['state']
        self.pub.publish(String(data=state))
        if state == 'offline':                    # 켤 때 잠깐 offline 은 정상 → 5초 넘게 이어질 때만 알림
            self.off_since = self.off_since or time.time()
            if time.time() - self.off_since > 5.0 and not self.off_told:
                self.event('⚠️', '팔 연결 안 됨 (USB·12V 전원 확인)')
                self.off_told = True
        else:
            self.off_since, self.off_told = None, False
        if state != self.last:
            self.get_logger().info(f'팔 상태: {state}')
            ev = arm_event(self.last, state)
            if ev:
                self.event(*ev)
            self.last = state


def main():
    rclpy.init()
    node = ArmBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
