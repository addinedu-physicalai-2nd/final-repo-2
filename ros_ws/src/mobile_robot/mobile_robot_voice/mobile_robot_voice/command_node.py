"""음성 명령 해석 노드. "핑키야, ~" 다음 말을 해석해서 맞는 기능을 부르고, 결과를 말로 알린다.

구독  /voice/command (std_msgs/String)   ← stt_node (호출어 뗀 문장)
발행  /robot/say     (std_msgs/String)   → tts_node
      /command/intent (std_msgs/String)  해석 결과 JSON (확인용)
      /robot/stop_lock (std_msgs/Bool)   "멈춰" → true (wheel_guard→twist_mux 가 바퀴 명령 전부 막음), 이동 명령 → false

명령 → 동작 (해석 규칙은 command_rules.py, 나중에 LLM 으로 바꿔도 출력 형식은 같음)
  받쳐줘   → /arm/support        (mobile_robot_arm)
  됐어     → /arm/done
  이리 와  → /person/select → /follow/enable true   (mobile_robot_perception, mobile_robot_approach)
  ○○ 가져와줘 → /mission/request {"cmd":"fetch","tool":...}   (mobile_robot_mission, 여러 단계라 임무 노드가 지휘)
  멈춰     → /follow/enable false + /arm/stop (+ 임무 중이면 /mission/request cancel)
  됐어     → 임무가 "잡으세요" 기다리는 중이거나 멈춘 상태면 /mission/request confirm, 아니면 /arm/done
  제자리로 가 / 홈으로 가 → /mission/request {"cmd":"home"} (임무 노드가 공구 정리 또는 arm_server home)
  ○○로 가/와 → 액션 /go_area (mobile_robot_navigation 의 go_area_server, 12-17): [빠지기] → Nav2 → [도킹]. 되는 자리는 서버가 판단
  그 밖    → "잘 못 알아들었어요"

거절 이유는 각 노드가 직접 /robot/say 로 말한다 (팔 작업 중, 이미 받치는 중 등).
이 노드는 받아들여졌을 때의 대답과, 기능 노드가 꺼져 있을 때만 말한다.
"""
import json

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from mobile_robot_interfaces.action import GoArea

from .command_rules import intent_text, parse


class CommandNode(Node):
    def __init__(self):
        super().__init__('command_node')
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.pub_intent = self.create_publisher(String, '/command/intent', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_lock = self.create_publisher(Bool, '/robot/stop_lock', latched)
        self.pub_lock.publish(Bool(data=False))
        self.pub_mission = self.create_publisher(String, '/mission/request', 10)
        self.mission = 'IDLE'
        self.create_subscription(String, '/mission/state', self.on_mission, latched)
        self.create_subscription(String, '/voice/command', self.on_command, 10)
        self.cli = {
            'support': self.create_client(Trigger, '/arm/support'),
            'done': self.create_client(Trigger, '/arm/done'),
            'arm_stop': self.create_client(Trigger, '/arm/stop'),
            'select': self.create_client(Trigger, '/person/select'),
            'follow': self.create_client(SetBool, '/follow/enable'),
        }
        self.go_ac = ActionClient(self, GoArea, 'go_area')
        self.go_gh = None          # 지금 가는 중인 목표 (멈춰 = 취소)
        self.go_busy = False
        self.get_logger().info('command_node 시작: /voice/command 대기')

    # ---------- 공통 ----------
    def event(self, icon, text):
        """터미널 한 줄 사건 (event_console 이 찍음)."""
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': self.get_name()},
                                                      ensure_ascii=False)))

    def say(self, text):
        self.get_logger().info(f'말하기: {text}')
        self.pub_say.publish(String(data=text))

    def call(self, name, req, on_done=None, missing=None):
        """서비스를 비동기로 부른다. 노드가 없으면 missing 문장을 말하고 False."""
        cli = self.cli[name]
        if not cli.service_is_ready():
            self.get_logger().warn(f'{cli.srv_name} 없음')
            if missing:
                self.say(missing)
            return False
        fut = cli.call_async(req)
        if on_done:
            fut.add_done_callback(lambda f: on_done(f.result()))
        return True

    # ---------- 명령 ----------
    def on_command(self, msg):
        intent = parse(msg.data)
        self.get_logger().info(f'"{msg.data}" → {intent}')
        self.event('🎤', f'"{msg.data.strip()}" → {intent_text(intent)}')
        self.pub_intent.publish(String(data=json.dumps(intent, ensure_ascii=False)))
        getattr(self, 'do_' + intent['action'])(intent)

    def do_support(self, _):
        if self.busy_with_mission():
            return
        self.call('support', Trigger.Request(), missing='팔이 준비되지 않았어요.',
                  on_done=lambda r: r.success and self.say('네, 트레이 받쳐 드릴게요.'))

    def do_done(self, _):
        if self.mission in ('WAIT_TAKE', 'STOPPED'):
            if self.mission == 'STOPPED':
                self.lock(False)          # 멈춘 뒤 '됐어' = 정리하라 → 잠금을 풀어야 몸 되돌리기가 안 막힘
            self.mission_req(cmd='confirm')
            return
        if self.busy_with_mission():
            return
        self.call('done', Trigger.Request(), missing='팔이 준비되지 않았어요.',
                  on_done=lambda r: r.success and self.say('네, 트레이 정리할게요.'))

    def on_mission(self, m):
        self.mission = m.data

    def mission_active(self):
        return self.mission not in ('IDLE', '', 'DONE', 'FAILED')

    def mission_req(self, **req):
        self.pub_mission.publish(String(data=json.dumps(req, ensure_ascii=False)))

    def busy_with_mission(self):
        if self.mission_active():
            self.say('지금 공구 전달 중이에요. 끝나고 불러 주세요.')
            return True
        return False

    def do_fetch(self, intent):
        self.lock(False)
        self.mission_req(cmd='fetch', tool=intent['target'])   # 대답은 임무 노드가 한다

    def do_store(self, intent):
        self.lock(False)
        self.mission_req(cmd='store', tool=intent.get('target') or '', slot=intent.get('slot') or 0)   # 대답은 임무 노드 (D55)

    def lock(self, on):
        self.pub_lock.publish(Bool(data=on))

    def do_come(self, _):
        if self.busy_with_mission():
            return
        self.lock(False)
        def after_select(r):
            if not r.success:
                self.say('사람을 찾을 수 없어요.')
                return
            req = SetBool.Request()
            req.data = True
            # 거절(팔 작업 중)은 approach_node 가 직접 이유를 말한다
            self.call('follow', req, missing='다가가기 노드가 켜져 있지 않아요.',
                      on_done=lambda r2: r2.success and self.say('네, 손 들어 주신 분께 갈게요.'))
        self.call('select', Trigger.Request(), on_done=after_select, missing='사람 인식 기능이 꺼져 있어요.')

    def do_stop(self, _):
        self.lock(True)
        if self.go_gh is not None:
            self.go_gh.cancel_goal_async()             # go_area 서버: Nav2 목표 취소 / 도킹 노드 정지
        req = SetBool.Request()
        req.data = False
        self.call('follow', req)
        self.call('arm_stop', Trigger.Request())
        if self.mission_active():
            self.mission_req(cmd='cancel')
        self.say('멈출게요.')

    def do_home(self, _):
        # 임무 중이든 아니든 임무 노드가 판단 (공구를 들고 있으면 제자리에 넣고, 아니면 찍어 둔 길로 home)
        self.lock(False)                  # 멈춤 잠금이 남아 있으면 몸 되돌리기가 막힘
        self.mission_req(cmd='home')

    def do_go(self, intent):
        """○○로 가/와 → 액션 /go_area (Nav2, 도킹 자리면 도킹까지). 결과는 끝날 때 말로."""
        area, name = intent.get('area'), intent.get('target') or '그곳'
        if not area:
            self.say(f'{name}(으)로는 갈 수 없어요.')
            return
        if self.go_busy:
            self.say('지금 이동 중이에요.')
            return
        if self.busy_with_mission():
            return
        if not self.go_ac.server_is_ready():
            self.say('이동 기능이 켜져 있지 않아요.')
            return
        self.lock(False)
        self.go_busy = True
        fut = self.go_ac.send_goal_async(GoArea.Goal(area=area))
        fut.add_done_callback(lambda f: self.on_go_accepted(f, name))
        self.say(f'네, {name}(으)로 갈게요.')
        self.event('🧭', f'go_area {area} 시작')

    def on_go_accepted(self, fut, name):
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.go_busy = False
            self.say('지금은 이동할 수 없어요.')
            return
        self.go_gh = gh
        gh.get_result_async().add_done_callback(lambda f: self.on_go_done(f, name))

    def on_go_done(self, fut, name):
        self.go_gh = None
        self.go_busy = False
        r = fut.result().result
        if r.code == GoArea.Result.SUCCEEDED:
            self.say(f'{name}에 도착했어요.')
        elif r.code == GoArea.Result.CANCELED:
            self.event('🛑', 'go_area 멈춤')
        else:
            self.say(f'{name}(으)로 못 갔어요.')
            self.event('⛔', r.message or 'go_area 실패')

    def do_unknown(self, _):
        self.say('잘 못 알아들었어요. 다시 말씀해 주세요.')


def main():
    rclpy.init()
    node = CommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
