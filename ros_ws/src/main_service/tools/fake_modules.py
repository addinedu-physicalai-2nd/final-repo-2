#!/usr/bin/env python3
"""가짜 모듈 3개 (mobile · assembly · openarm): main_service 를 로봇 없이 시험.

받은 TaskCommand 마다 ACCEPTED → RUNNING → (delay 초 뒤) SUCCEEDED 를 보냄. 모르는 type 은 REJECTED.
모바일 칸 [주슬롯, 보조슬롯] 을 흉내내 /mobile/slots 로 알림 (위 카메라 확인 흉내):
  take_tool → 주슬롯 = 공구, move_to_aux → 주슬롯 공구를 보조슬롯으로, hang_tool(오픈암) → 보조슬롯 비움,
  store_tool → 그 칸 = 공구

  ros2 run main_service fake_modules.py
  ros2 run main_service fake_modules.py --ros-args -p delay:=0.5 -p fail:=deliver -p loaded:="['driver', '']"
  ros2 run main_service fake_modules.py --ros-args -p only:=mobile     # 모바일만 가짜 (조립 셀·오픈암은 진짜, 브리지로)
"""
import rclpy
from factory_interfaces.msg import MobileSlotState, ModuleState, TaskCommand, TaskEvent
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

TYPES = {
    'mobile': {'go_area', 'come_to_person', 'store_tool', 'support_tray', 'arm_home', 'confirm', 'take_tool', 'move_to_aux', 'fetch_tool'},
    'assembly': {'assemble', 'deliver'},
    'openarm': {'pick_tool', 'tray_home', 'hang_tool'},
}


class FakeModules(Node):
    def __init__(self):
        super().__init__('fake_modules')
        self.delay = float(self.declare_parameter('delay', 1.0).value)
        self.fail = str(self.declare_parameter('fail', '').value)          # 이 type 은 FAILED
        self.silent = str(self.declare_parameter('silent', '').value)      # 이 모듈은 응답 안 함 (꺼짐 흉내)
        self.no_slots = bool(self.declare_parameter('no_slots', False).value)   # /mobile/slots 안 보냄
        only = str(self.declare_parameter('only', '').value)                 # 이 모듈만 가짜 (쉼표로 여러 개, 빈 값 = 셋 다)
        self.mods = [m for m in TYPES if not only or m in [x.strip() for x in only.split(',')]]
        loaded = list(self.declare_parameter('loaded', ['', '']).value)
        self.slots = [str(x) for x in loaded]
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ev_pub, self.st_pub, self.seen, self.running = {}, {}, set(), {}
        for m in self.mods:
            self.ev_pub[m] = self.create_publisher(TaskEvent, f'/{m}/task/event', 50)
            self.st_pub[m] = self.create_publisher(ModuleState, f'/{m}/state', latched)
            self.create_subscription(TaskCommand, f'/{m}/task/command', lambda c, m=m: self.on_cmd(m, c), 20)
            self.running[m] = None
        self.slot_pub = self.create_publisher(MobileSlotState, '/mobile/slots', latched) if 'mobile' in self.mods else None
        self.create_timer(1.0, self.publish_states)
        self.publish_slots()
        self.get_logger().info(f'가짜 모듈 켬 {self.mods} (delay {self.delay} s, fail "{self.fail}", 칸 {self.slots})')

    def event(self, m, task_id, state, stage='', msg=''):
        e = TaskEvent()
        e.stamp = self.get_clock().now().to_msg()
        e.task_id, e.module_id, e.state, e.stage, e.message = task_id, m, state, stage, msg
        e.progress = -1.0
        self.ev_pub[m].publish(e)

    def publish_states(self):
        for m in self.mods:
            s = ModuleState()
            s.stamp = self.get_clock().now().to_msg()
            s.module_id = m
            r = self.running[m]
            s.state = ModuleState.RUNNING if r else ModuleState.IDLE
            s.task_id = r[0] if r else ''
            s.queue_len = 1 if r else 0
            s.message = f'{r[1]} 중 (가짜)' if r else '대기 (가짜)'
            self.st_pub[m].publish(s)

    def publish_slots(self):
        if self.no_slots or self.slot_pub is None:
            return
        s = MobileSlotState()
        s.stamp = self.get_clock().now().to_msg()
        s.slot_tool = list(self.slots)
        s.known = True
        s.product_count = -1
        self.slot_pub.publish(s)

    def on_cmd(self, m, c):
        if m == self.silent:
            return
        if c.task_id in self.seen:                    # 다시 온 같은 명령은 무시 (팀 규칙)
            return
        self.seen.add(c.task_id)
        if c.type == 'cancel':
            self.event(m, c.task_id, TaskEvent.ACCEPTED)
            r = self.running[m]
            if r and r[0] == c.target_task_id:
                r[2].cancel()
                self.running[m] = None
                self.event(m, r[0], TaskEvent.CANCELED, msg='cancel 받음')
            self.event(m, c.task_id, TaskEvent.SUCCEEDED)
            return
        if c.type not in TYPES[m]:
            self.event(m, c.task_id, TaskEvent.REJECTED, msg=f'모르는 type {c.type}')
            return
        self.get_logger().info(f'[{m}] {c.type} tool={c.tool!r} slot={c.slot} area={c.area!r} count={c.count} ({c.task_id})')
        self.event(m, c.task_id, TaskEvent.ACCEPTED)
        self.event(m, c.task_id, TaskEvent.RUNNING, stage=c.type, )

        def done():
            t.cancel()
            self.running[m] = None
            if c.type == self.fail:
                self.event(m, c.task_id, TaskEvent.FAILED, msg='가짜 실패')
                return
            if c.type == 'take_tool':                  # OMX 가 트레이에서 집어 주슬롯
                self.slots[0] = c.tool
            if c.type == 'fetch_tool' and 0 < c.slot <= len(self.slots):   # 사람에게 들어 줌 → 칸 비움
                self.slots[c.slot - 1] = ''
            if c.type == 'move_to_aux':                # 주슬롯 → 보조슬롯
                self.slots[1], self.slots[0] = self.slots[0], ''
            if c.type == 'hang_tool':                  # 오픈암 오른팔이 보조슬롯에서 집어 감
                self.slots[1] = ''
            if c.type == 'store_tool' and 0 < c.slot <= len(self.slots):   # 사람이 넣음 → 카메라 확인
                self.slots[c.slot - 1] = c.tool or '?'
            if c.type in ('take_tool', 'move_to_aux', 'hang_tool', 'store_tool', 'fetch_tool'):
                self.publish_slots()
            self.event(m, c.task_id, TaskEvent.SUCCEEDED)
        t = self.create_timer(self.delay, done)
        self.running[m] = (c.task_id, c.type, t)


def main():
    rclpy.init()
    n = FakeModules()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
