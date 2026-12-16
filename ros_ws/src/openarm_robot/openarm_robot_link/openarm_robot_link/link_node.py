"""① 입구층: main_service ↔ 오픈암 모듈 (도메인 51, factory_interfaces 만 밖으로)

  /openarm/task/command (TaskCommand)  → type load_tool 이면 mission_node 의 LoadTool action 으로
  /openarm/task/event   (TaskEvent)    ← ACCEPTED → RUNNING(stage 바뀔 때) → SUCCEEDED/FAILED/CANCELED
  /openarm/state        (ModuleState)  ← state_period_s 마다 + 바뀔 때

규칙 (factory_interfaces/README.md):
  - 모르는 type → REJECTED
  - 같은 task_id 다시 오면 무시 (이미 끝났으면 끝 이벤트만 다시 보냄)
  - cancel → target_task_id 가 지금 작업이면 action cancel, 큐에 있으면 큐에서 빼고 CANCELED
작업은 한 번에 하나. 나머지는 큐.
"""
import collections

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from factory_interfaces.msg import ModuleState, TaskCommand, TaskEvent
from openarm_robot_interfaces.action import LoadTool

TYPES = ('load_tool', 'cancel')


class LinkNode(Node):
    def __init__(self):
        super().__init__('link_node')
        self.module = self.declare_parameter('module_id', 'openarm').value
        self.station = self.declare_parameter('station_id', '').value
        period = self.declare_parameter('state_period_s', 1.0).value

        rel = ReliabilityPolicy.RELIABLE
        ns = f'/{self.module}'
        self.sub = self.create_subscription(TaskCommand, f'{ns}/task/command', self.on_cmd,
                                            QoSProfile(depth=20, reliability=rel))
        self.ev_pub = self.create_publisher(TaskEvent, f'{ns}/task/event', QoSProfile(depth=50, reliability=rel))
        self.st_pub = self.create_publisher(ModuleState, f'{ns}/state',
                                            QoSProfile(depth=1, reliability=rel,
                                                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ac = ActionClient(self, LoadTool, 'mission_node/load_tool')

        self.queue = collections.deque()   # TaskCommand
        self.cur = None                    # 지금 TaskCommand
        self.goal = None                   # ClientGoalHandle
        self.last_stage = ''
        self.done = {}                     # task_id → 끝 TaskEvent (중복 대비)
        self.seen = set()
        self.state, self.msg = ModuleState.IDLE, ''
        self.create_timer(period, self.pub_state)
        self.create_timer(1.0, self.next)          # mission_node 가 늦게 뜬 경우 다시 시도
        self.get_logger().info(f'{ns}/task/command 대기')

    # ------------------------------------------------------------ 보내기
    def event(self, task_id, state, stage='', progress=-1.0, message=''):
        e = TaskEvent(task_id=task_id, module_id=self.module, state=state, stage=stage,
                      progress=float(progress), message=message)
        e.stamp = self.get_clock().now().to_msg()
        self.ev_pub.publish(e)
        if state >= TaskEvent.SUCCEEDED:
            self.done[task_id] = e
        return e

    def pub_state(self):
        s = ModuleState(module_id=self.module, station_id=self.station, state=self.state,
                        task_id=self.cur.task_id if self.cur else '',
                        queue_len=len(self.queue) + (1 if self.cur else 0), message=self.msg)
        s.stamp = self.get_clock().now().to_msg()
        self.st_pub.publish(s)

    def set_state(self, st, msg=''):
        self.state, self.msg = st, msg
        self.pub_state()

    # ------------------------------------------------------------ 받기
    def on_cmd(self, c):
        if c.module_id and c.module_id != self.module:
            return
        if c.task_id in self.done:                       # 재전송: 끝 상태만 다시
            self.ev_pub.publish(self.done[c.task_id])
            return
        if c.task_id in self.seen:
            return
        self.seen.add(c.task_id)
        if c.type not in TYPES:
            self.event(c.task_id, TaskEvent.REJECTED, message=f'모르는 type: {c.type}')
            return
        if c.type == 'cancel':
            self.cancel(c)
            return
        if not c.tool:
            self.event(c.task_id, TaskEvent.REJECTED, message='tool 이 비었음')
            return
        self.event(c.task_id, TaskEvent.ACCEPTED, stage='queued', progress=0.0)
        self.queue.append(c)
        self.next()

    def cancel(self, c):
        t = c.target_task_id
        for q in list(self.queue):
            if q.task_id == t:
                self.queue.remove(q)
                self.event(t, TaskEvent.CANCELED, message='시작 전 취소')
                break
        else:
            if self.cur and self.cur.task_id == t and self.goal:
                self.get_logger().info(f'취소 요청 {t} (하던 동작은 안전한 데까지)')
                self.goal.cancel_goal_async()
        self.event(c.task_id, TaskEvent.SUCCEEDED, stage='cancel')
        self.pub_state()

    # ------------------------------------------------------------ 실행
    def next(self):
        if self.cur or not self.queue:
            return
        if not self.ac.wait_for_server(timeout_sec=1.0):
            self.set_state(ModuleState.WAITING, 'mission_node 없음')   # 1 s 타이머가 다시 시도
            return
        self.cur = self.queue.popleft()
        self.last_stage = ''
        g = LoadTool.Goal(task_id=self.cur.task_id, tool=self.cur.tool, slot=self.cur.slot)
        self.set_state(ModuleState.RUNNING, f'{self.cur.tool} 적재')
        f = self.ac.send_goal_async(g, feedback_callback=self.on_fb)
        f.add_done_callback(self.on_goal)

    def on_goal(self, f):
        self.goal = f.result()
        if not self.goal.accepted:
            self.finish(TaskEvent.FAILED, 'mission_node 거절')
            return
        self.goal.get_result_async().add_done_callback(self.on_result)

    def on_fb(self, fb):
        fb = fb.feedback
        if fb.stage != self.last_stage:
            self.last_stage = fb.stage
            self.event(self.cur.task_id, TaskEvent.RUNNING, stage=fb.stage, progress=fb.progress)

    def on_result(self, f):
        r = f.result().result
        st = {'done': TaskEvent.SUCCEEDED, 'canceled': TaskEvent.CANCELED}.get(r.state, TaskEvent.FAILED)
        if r.ok:
            st = TaskEvent.SUCCEEDED
        self.finish(st, r.message)

    def finish(self, st, message):
        self.event(self.cur.task_id, st, stage=self.last_stage, progress=1.0 if st == TaskEvent.SUCCEEDED else -1.0,
                   message=message)
        self.cur, self.goal = None, None
        self.set_state(ModuleState.IDLE, message)
        self.next()


def main():
    rclpy.init()
    n = LinkNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
