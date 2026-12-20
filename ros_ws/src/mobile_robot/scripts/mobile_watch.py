#!/usr/bin/env python3
"""mobile_watch (12-19): 메인 ↔ 모바일 신호를 사람 말로 한 줄씩 (보기만, 아무것도 보내지 않음).

  메인 → 모바일  /mobile/task/command  "명령  메인: 망치 트레이에서 받기 (c-5)"
  모바일 → 메인  /mobile/task/event    "  받음 / 공구 들고 트레이 치우길 기다림 / 성공 / 실패: 이유"
  모바일 상태    /mobile/state         바뀔 때만 "  상태: 기다리는 중 — 트레이에서 공구를 받아 들고 기다림"
노드가 아직 없어도 기다림. 끄기: Ctrl+C
"""
import time

import rclpy
from factory_interfaces.msg import ModuleState, TaskCommand, TaskEvent
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

TOOL = {'driver': '드라이버', 'hammer': '망치', 'axe': '도끼', 'wrench': '스패너'}
AREA = {'workspace': '작업장', 'assembly': '조립대', 'openarm': '오픈암'}
EV = {0: '받음', 1: '', 2: '성공', 3: '실패', 4: '취소됨', 5: '거절'}
ST = {0: '대기', 1: '작업 중', 2: '기다리는 중', 3: '오류', 4: '멈춤'}


def title(c):
    t = TOOL.get(c.tool, c.tool)
    return {
        'go_area': f'{AREA.get(c.area, c.area)}(으)로 이동',
        'take_from_tray': f'{t} 트레이에서 받기',
        'fetch_tool': f'{t} 가져다주기',
        'store_tool': f'{c.slot}번 칸에 공구 넣기' if c.slot > 0 else '공구 넣기',
        'move_to_aux': f'{t} 반납 (1→2번 칸)',
        'come_to_person': '사람에게 가기',
        'support_tray': '트레이 받치기',
        'arm_home': '팔 제자리',
        'confirm': '됐어 (확인)',
        'cancel': '멈춰 (취소)',
    }.get(c.type, c.type)


class Watch(Node):
    def __init__(self):
        super().__init__('mobile_watch')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TaskCommand, '/mobile/task/command', self.on_cmd, 10)
        self.create_subscription(TaskEvent, '/mobile/task/event', self.on_ev, 10)
        self.create_subscription(ModuleState, '/mobile/state', self.on_st, latched)
        self.last = None
        self.say('메인 ↔ 모바일 신호 보는 중 (Ctrl+C 끄기)')

    @staticmethod
    def say(t):
        print(time.strftime('%H:%M:%S  ') + t, flush=True)

    def on_cmd(self, c):
        who = '화면' if c.job_id == 'HMI' else '메인'
        print(f'------------ {title(c)} ------------', flush=True)
        self.say(f'명령  {who}: {title(c)}  ({c.task_id})')

    def on_ev(self, e):
        w = EV.get(e.state, str(e.state))
        code = e.message.isupper() and ' ' not in e.message
        if e.state == 1:
            if e.stage:
                self.say(f'진행  {e.stage}')
            return
        msg = f': {e.message}' if e.message and not code and e.state >= 3 else ''
        self.say(f'{"결과" if e.state >= 2 else "진행"}  {w}{msg}  ({e.task_id})')

    def on_st(self, s):
        key = (s.state, s.message)
        if key != self.last:
            self.last = key
            if s.state == 1:
                return   # 작업 중 상태는 '진행' 줄과 같아서 안 냄
            self.say(f'상태  {ST.get(s.state, s.state)}' + (f': {s.message}' if s.message else ''))


def main():
    rclpy.init()
    n = Watch()
    try:
        rclpy.spin(n)
    except BaseException:
        pass
    finally:
        try:
            n.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
