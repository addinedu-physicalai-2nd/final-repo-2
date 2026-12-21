"""main_service 없이 오픈암 모듈 시험: TaskCommand 를 보내고 TaskEvent 를 출력.

  ros2 run openarm_robot_tools robot_cli pick hammer          # pick_tool  (집어서 트레이 → 카트 자세 대기)
  ros2 run openarm_robot_tools robot_cli tray_out             # tray_out   (right_receive → 카트 자세, 모바일 쪽으로)
  ros2 run openarm_robot_tools robot_cli tray_home            # tray_home  (트레이 거치대에 놓고 standby)
  ros2 run openarm_robot_tools robot_cli hang hammer --slot 2 # hang_tool  (보조슬롯 공구 집어 걸기)
  ros2 run openarm_robot_tools robot_cli cancel <task_id>
  ros2 run openarm_robot_tools robot_cli watch                 # 이벤트·상태만 보기
같은 ROS_DOMAIN_ID(51) 에서 실행.
"""
import argparse
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from factory_interfaces.msg import ModuleState, TaskCommand, TaskEvent

EV = {v: k for k, v in vars(TaskEvent).items() if k.isupper() and isinstance(v, int)}
ST = {v: k for k, v in vars(ModuleState).items() if k.isupper() and isinstance(v, int)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['pick', 'tray_out', 'tray_home', 'hang', 'load', 'cancel', 'watch'])
    ap.add_argument('arg', nargs='?', default='')
    ap.add_argument('--slot', type=int, default=-1)
    ap.add_argument('--module', default='openarm')
    a = ap.parse_args()

    rclpy.init()
    n = rclpy.create_node('openarm_robot_cli')
    rel = ReliabilityPolicy.RELIABLE
    ns = f'/{a.module}'
    pub = n.create_publisher(TaskCommand, f'{ns}/task/command', QoSProfile(depth=20, reliability=rel))
    task_id = f'cli{time.strftime("%m%d%H%M%S")}'
    done = [False]

    def on_ev(e):
        print(f'[event] {e.task_id} {EV.get(e.state, e.state)} stage={e.stage} progress={e.progress:.2f} {e.message}')
        if e.task_id == task_id and e.state >= TaskEvent.SUCCEEDED:
            done[0] = True

    n.create_subscription(TaskEvent, f'{ns}/task/event', on_ev, QoSProfile(depth=50, reliability=rel))
    n.create_subscription(ModuleState, f'{ns}/state',
                          lambda s: print(f'[state] {ST.get(s.state, s.state)} task={s.task_id} q={s.queue_len} {s.message}')
                          if a.cmd == 'watch' else None,
                          QoSProfile(depth=1, reliability=rel, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if a.cmd != 'watch':
        c = TaskCommand(task_id=task_id, job_id='CLI', module_id=a.module, slot=a.slot)
        if a.cmd in ('pick', 'load'):
            c.type, c.tool = 'pick_tool', a.arg
        elif a.cmd == 'tray_out':
            c.type, c.tool = 'tray_out', a.arg or ''
        elif a.cmd == 'tray_home':
            c.type = 'tray_home'
        elif a.cmd == 'hang':
            c.type, c.tool = 'hang_tool', a.arg
            c.slot = a.slot if a.slot > 0 else 2
        else:
            c.type, c.target_task_id = 'cancel', a.arg
        t0 = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t0 < 5:   # 받는 쪽이 붙을 때까지
            rclpy.spin_once(n, timeout_sec=0.1)
        c.stamp = n.get_clock().now().to_msg()
        pub.publish(c)
        print(f'보냄: {c.type} {c.tool or c.target_task_id} (task_id {task_id})')
    try:
        while rclpy.ok() and not done[0]:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
