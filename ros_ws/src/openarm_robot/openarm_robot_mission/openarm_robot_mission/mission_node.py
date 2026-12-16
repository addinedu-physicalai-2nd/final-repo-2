"""② 임무층: 공구 적재 (LoadTool action 서버 ~/load_tool). orchestrator.py main() 의 1~8단계 이식.

  1 picking   왼팔 forward → policy_node 로 ACT 집기
  2 handover  왼팔 left_handover + 오른팔 right_receive (parallel 이면 동시)
  4 release   왼팔 그리퍼 크게 열기 → left_release_exit (없으면 관절 하나 빼기)
  5 to_cart   오른팔 right_receive → right_cart_above (Cartesian, 서빙판 기울기 유지)
  6           왼팔 left_start (parallel 이면 오른팔이 출발한 뒤 동시에)
  7 pouring   오른팔 right_decline 만큼 기울였다 되돌리기 (없으면 tilt_joint/tilt_deg)
  8 returning 오른팔 right_standby (없으면 시작 때 자세), 왼팔 forward 로 되돌림

기다리는 동안 다른 노드의 action 결과가 와야 해서 MultiThreadedExecutor + 폴링으로 기다림.
기록: log_file (CSV: task_id, request_time, tool_id, status, start_time, end_time)
"""
import csv
import os
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from openarm_robot_interfaces.action import ArmMove, LoadTool, PolicyRun

RIGHT = [f'openarm_right_joint{i}' for i in range(1, 8)]


class Fail(Exception):
    pass


class Canceled(Exception):
    pass


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.p = dict(
            parallel=P('parallel', True), left_trigger=P('left_trigger_rad', 0.1), left_delay=P('left_delay_s', 1.0),
            check_grasp=P('check_grasp', False), cmin=P('closed_min', 0.002), cmax=P('closed_max', 0.015),
            open=P('release_open', 0.04), release_wait=P('release_wait_s', 0.5),
            exit_joint=P('exit_joint', 4), exit_deg=P('exit_deg', -10.0), exit_vel=P('exit_vel', 0.3),
            yaw_dir=P('yaw_dir', '-'), lift=P('lift', 0.05), cart_speed=P('cart_speed', 0.2),
            pour_hold=P('pour_hold_s', 1.5), pour_vel=P('pour_vel', 0.3),
            tilt_joint=P('tilt_joint', 7), tilt_deg=P('tilt_deg', 45.0),
            ckpt=P('ckpt', 'last'), policy_timeout=P('policy_timeout_s', 60.0), auto_stop=P('auto_stop', True),
            until=P('until_step', 8),
        )
        # 공구 id → 모델 이름 ("driver:screwdriver"). 없는 id 는 그대로 모델 이름으로
        self.tool_map = dict(s.split(':', 1) for s in P('tool_models', ['driver:screwdriver']) if ':' in s)
        self.log_file = os.path.expanduser(P('log_file', '~/openarm_task_log.csv'))

        self.cb = ReentrantCallbackGroup()
        self.state = {}
        self.create_subscription(JointState, '/joint_states', self._js, 10, callback_group=self.cb)
        self.arm = ActionClient(self, ArmMove, 'arm_node/move', callback_group=self.cb)
        self.policy = ActionClient(self, PolicyRun, 'policy_node/run', callback_group=self.cb)
        self.busy = threading.Lock()
        self.gh = None
        self.subs = []               # 진행 중인 하위 goal (취소 전달)
        ActionServer(self, LoadTool, '~/load_tool', self.execute, callback_group=self.cb,
                     goal_callback=lambda _: GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT,
                     cancel_callback=self.on_cancel)
        self.get_logger().info('mission_node 준비 (LoadTool ~/load_tool)')

    def _js(self, m):
        for i, n in enumerate(m.name):
            self.state[n] = m.position[i]

    def q_right(self):
        return np.array([self.state.get(j, 0.0) for j in RIGHT])

    # ------------------------------------------------------------ 하위 action
    def _check_cancel(self):
        if self.gh is not None and self.gh.is_cancel_requested:
            raise Canceled()

    def send(self, client, goal):
        """goal 보내고 handle 반환 (기다리지 않음)."""
        if not client.wait_for_server(timeout_sec=5.0):
            raise Fail(f'{client._action_name} 서버 없음 (openarm.launch.xml 확인)')
        f = client.send_goal_async(goal)
        while not f.done():
            time.sleep(0.01)
        h = f.result()
        if not h.accepted:
            raise Fail(f'{client._action_name} 거절 (같은 팔이 다른 동작 중?)')
        self.subs.append(h)
        return h

    def result(self, h):
        f = h.get_result_async()
        while not f.done():
            self._check_cancel()
            time.sleep(0.02)
        self.subs.remove(h)
        r = f.result().result
        if not getattr(r, 'ok', False):
            raise Canceled() if self.gh.is_cancel_requested else Fail(r.message)
        return r

    def arm_do(self, **kw):
        return self.result(self.send(self.arm, ArmMove.Goal(**kw)))

    def has_pose(self, name):
        h = self.send(self.arm, ArmMove.Goal(skill='has_pose', pose=name))
        f = h.get_result_async()
        while not f.done():
            time.sleep(0.01)
        self.subs.remove(h)
        return f.result().result.ok

    def sleep(self, t):
        end = time.time() + t
        while time.time() < end:
            self._check_cancel()
            time.sleep(0.02)

    # ------------------------------------------------------------ action 서버
    def on_cancel(self, _):
        for h in list(self.subs):
            h.cancel_goal_async()
        return CancelResponse.ACCEPT

    def execute(self, gh):
        with self.busy:
            self.gh = gh
            g = gh.request
            r = LoadTool.Result()
            row = {'task_id': g.task_id or datetime.now().strftime('%Y%m%d%H%M%S'),
                   'request_time': datetime.now().isoformat(timespec='seconds'), 'tool_id': g.tool,
                   'status': 'picking', 'start_time': datetime.now().isoformat(timespec='seconds'), 'end_time': ''}
            try:
                self.run(g, row)
                r.ok, r.state, r.message = True, 'done', ''
                row['status'] = 'done'
                gh.succeed()
            except Canceled:
                r.ok, r.state, r.message = False, 'canceled', '취소'
                row['status'] = 'cancelled'
                gh.canceled()
            except Exception as e:  # noqa: BLE001
                r.ok, r.state, r.message = False, 'failed', str(e)
                row['status'] = 'failed'
                self.get_logger().error(f'실패: {e}  — 팔은 마지막 명령 위치에서 정지')
                gh.abort()
            finally:
                row['end_time'] = datetime.now().isoformat(timespec='seconds')
                self.log(row)
                self.gh = None
                self.subs.clear()
            return r

    def log(self, row):
        new = not os.path.exists(self.log_file)
        with open(self.log_file, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(row))
            if new:
                w.writeheader()
            w.writerow(row)

    # ------------------------------------------------------------ 시나리오
    def run(self, g, row):
        p = self.p
        fbm = LoadTool.Feedback()

        def stage(step, name, prog):
            self._check_cancel()
            row['status'] = name
            fbm.step, fbm.stage, fbm.progress = step, name, float(prog)
            self.gh.publish_feedback(fbm)
            self.get_logger().info(f'[{step}] {name}')

        for need in ('left_start', 'left_handover', 'right_receive', 'right_cart_above'):
            if not self.has_pose(need):
                raise Fail(f'저장 자세 없음: {need}')
        right_home = None if self.has_pose('right_standby') else self.q_right().tolist()

        # 1 집기
        stage(1, 'picking', 0.0)
        self.arm_do(skill='mode', arm='left', controller='forward')
        model = self.tool_map.get(g.tool, g.tool)
        pr = self.result(self.send(self.policy, PolicyRun.Goal(tool=model, ckpt=p['ckpt'],
                                                               timeout_sec=float(p['policy_timeout']),
                                                               auto_stop=p['auto_stop'])))
        if p['check_grasp'] and not (p['cmin'] < pr.finger < p['cmax']):
            raise Fail(f'잡기 실패로 판단 (finger={pr.finger:.4f})')

        # 2·3 전달 자세
        stage(2, 'handover', 0.15)
        if p['parallel']:
            self.arm_do(skill='both', pose='left_handover', pose2='right_receive')
        else:
            self.arm_do(skill='joint', arm='left', pose='left_handover')
            self.arm_do(skill='joint', arm='right', pose='right_receive')

        # 4 놓기 → 팔 빼기
        stage(4, 'release', 0.3)
        self.arm_do(skill='grip', arm='left', value=float(p['open']), fast=True)
        self.sleep(p['release_wait'])
        if self.has_pose('left_release_exit'):
            self.arm_do(skill='joint', arm='left', pose='left_release_exit', vel=float(p['exit_vel']))
        elif p['exit_joint']:
            self.arm_do(skill='offset', arm='left', joint=int(p['exit_joint']), value=float(p['exit_deg']),
                        vel=float(p['exit_vel']))
        if p['until'] < 5:
            return

        # 5 카트 위로 (+6 왼팔 복귀 겹치기)
        stage(5, 'to_cart', 0.45)
        q0 = self.q_right()
        cart = self.send(self.arm, ArmMove.Goal(skill='cartesian', arm='right', ref_pose='right_receive',
                                                pose='right_cart_above', yaw_dir=p['yaw_dir'],
                                                lift=float(p['lift']), speed=float(p['cart_speed'])))
        left_h = None
        if p['parallel']:
            fr = cart.get_result_async()
            while not fr.done() and np.max(np.abs(self.q_right() - q0)) < p['left_trigger']:
                self._check_cancel()
                time.sleep(0.05)
            if not fr.done():
                self.sleep(p['left_delay'])
                left_h = self.send(self.arm, ArmMove.Goal(skill='joint', arm='left', pose='left_start'))
        self.result(cart)
        if left_h:
            self.result(left_h)
        else:
            stage(6, 'returning_left', 0.6)
            self.arm_do(skill='joint', arm='left', pose='left_start')
        if p['until'] < 7:
            return

        # 7 붓기
        stage(7, 'pouring', 0.7)
        if self.has_pose('right_decline'):
            self.arm_do(skill='tilt', arm='right', pose='right_decline', ref_pose='right_cart_above',
                        vel=float(p['pour_vel']), hold=float(p['pour_hold']))
        else:
            j, d = int(p['tilt_joint']), float(p['tilt_deg'])
            self.arm_do(skill='offset', arm='right', joint=j, value=d, vel=float(p['pour_vel']))
            self.sleep(p['pour_hold'])
            self.arm_do(skill='offset', arm='right', joint=j, value=-d)

        # 8 복귀
        stage(8, 'returning', 0.9)
        if right_home is None:
            self.arm_do(skill='joint', arm='right', pose='right_standby')
        else:
            self.arm_do(skill='joint', arm='right', values=right_home)
        self.arm_do(skill='mode', arm='left', controller='forward')


def main():
    rclpy.init()
    n = MissionNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
