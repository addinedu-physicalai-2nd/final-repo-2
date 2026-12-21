#!/usr/bin/env python3
"""② 작업 실행층: link_node 의 RunTask goal → 실물에서 검증한 데모 스크립트를 subprocess 로 실행.

  pick_tool(tool) : [oa_lerobot.sh left] scenario1_run.py <tool> --cart ''  (왼팔 ACT ∥ 트레이 집기 → 놓기 → right_receive 대기)
  tray_out        : scenario1_run.py --cart-only --cart-exit ''   (right_receive → right_cart_omx, 모바일 도킹 뒤)
  tray_home       : scenario1_run.py --cart-only --tray-home      (빼기 → right_receive → 거치대에 놓기 → standby)
  hang_tool(tool) : take_to_hang.py --hang --tool <model>        (보조슬롯 공구 IK 집기 → right_hang_start → 걸기 ACT v2, 12-21)

스크립트는 script_dir (기본 ~/dev_ws/edu_openarm, 교안 워크스페이스) 에 있는 것을 씀.
스크립트가 '@@stage <이름> <진행률>' 줄을 찍으면 feedback 으로 넘김 (link_node 가 TaskEvent RUNNING 으로 바꿈).
끝 = 종료 코드 0 이면 성공. 취소 = 프로세스 그룹에 SIGINT (스크립트가 정책 취소·지금 자리 붙잡기) → cancel_wait_s 뒤 SIGTERM.
출력은 터미널과 log_dir/<task_id>.log 에 같이 남김.
"""
import os
import shlex
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from openarm_robot_interfaces.action import RunTask


class TaskRunner(Node):
    def __init__(self):
        super().__init__('task_runner')
        self.script_dir = os.path.expanduser(self.declare_parameter('script_dir', '~/dev_ws/edu_openarm').value)
        self.python = self.declare_parameter('python', '/usr/bin/python3').value
        self.log_dir = os.path.expanduser(self.declare_parameter('log_dir', '~/openarm_logs/tasks').value)
        self.cancel_wait = float(self.declare_parameter('cancel_wait_s', 20.0).value)
        # 공구 id → 모델 이름 (act_pick_<모델>, act_take_<모델>, act_hang_<모델>)
        tm = self.declare_parameter('tool_models', ['driver:screwdriver', 'drill:power_drill']).value
        self.tool_models = dict(x.split(':', 1) for x in tm if ':' in x)
        self.pick_tools = list(self.declare_parameter('pick_tools', ['hammer', 'axe', 'driver']).value)
        self.hang_tools = list(self.declare_parameter('hang_tools', ['hammer']).value)
        # 스크립트에 더 넘길 옵션 (예: pick_args "--policy-timeout 25")
        self.args = {t: self.declare_parameter(f'{t}_args', '').value for t in ('pick_tool', 'tray_out', 'tray_home', 'hang_tool')}
        # true = pick_tool 은 트레이를 right_receive 까지만 (모바일 쪽으로 빼기는 tray_out). false = 예전처럼 한 번에 right_cart_omx
        self.pick_stop_receive = bool(self.declare_parameter('pick_stop_receive', True).value)
        # pick_tool 전에 LeRobot 설정을 왼팔 프로필로 (hang_tool 이 오른팔 프로필로 바꿔 놓았을 수 있음). "" = 안 바꿈
        self.pick_profile = self.declare_parameter('pick_profile', 'left').value
        os.makedirs(self.log_dir, exist_ok=True)
        self.proc = None
        self.lock = threading.Lock()
        self.srv = ActionServer(self, RunTask, 'task_runner/run', execute_callback=self.execute,
                                goal_callback=self.on_goal, cancel_callback=self.on_cancel,
                                callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'task_runner/run 대기 (스크립트 {self.script_dir})')

    # ------------------------------------------------------------------ goal
    def command(self, g):
        model = self.tool_models.get(g.tool, g.tool)
        if g.type == 'pick_tool':
            if self.pick_tools and g.tool not in self.pick_tools:
                return None, f'pick_tool 은 {self.pick_tools} 만 (받은 것 {g.tool})'
            cmd = [self.python, 'scenario1_run.py', g.tool] + (['--cart', ''] if self.pick_stop_receive else [])
        elif g.type == 'tray_out':
            cmd = [self.python, 'scenario1_run.py', g.tool or 'hammer', '--cart-only', '--cart-exit', '']
        elif g.type == 'tray_home':
            cmd = [self.python, 'scenario1_run.py', 'hammer', '--cart-only', '--tray-home']
        elif g.type == 'hang_tool':
            if self.hang_tools and g.tool not in self.hang_tools:
                return None, f'hang_tool 은 {self.hang_tools} 만 (받은 것 {g.tool}, 걸기 모델·자세 필요)'
            # IK 로 right_take_before 집기 → right_hang_start → hang_demo --holding --auto (act_hang_<모델>_v2)
            cmd = [self.python, 'take_to_hang.py', '--hang', '--tool', model]
        else:
            return None, f'모르는 type {g.type}'
        script = os.path.join(self.script_dir, cmd[1])
        if not os.path.exists(script):
            return None, f'{script} 없음'
        cmd[1] = script
        return cmd + shlex.split(self.args.get(g.type, '')), ''

    def on_goal(self, g):
        with self.lock:
            busy = self.proc is not None and self.proc.poll() is None
        if busy:
            self.get_logger().warn(f'{g.task_id}: 이미 실행 중 → 거절')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_cancel(self, _gh):
        with self.lock:
            p = self.proc
        if p is not None and p.poll() is None:
            self.get_logger().info('취소 → SIGINT (스크립트가 안전한 데까지 마치고 멈춤)')
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        return CancelResponse.ACCEPT

    def execute(self, gh):
        g = gh.request
        res = RunTask.Result()
        cmd, why = self.command(g)
        if cmd is None:
            gh.abort()
            res.ok, res.message = False, why
            self.get_logger().error(f'{g.task_id}: {why}')
            return res
        log_path = os.path.join(self.log_dir, f'{time.strftime("%m%d-%H%M%S")}_{g.type}_{g.task_id or "x"}.log')
        self.get_logger().info(f'{g.task_id} {g.type} {g.tool}: {" ".join(cmd)}  (로그 {log_path})')
        env = dict(os.environ, PYTHONUNBUFFERED='1')
        lr = os.path.join(self.script_dir, 'oa_lerobot.sh')
        if g.type == 'pick_tool' and self.pick_profile and os.path.exists(lr):
            r = subprocess.run(['bash', lr, self.pick_profile], cwd=self.script_dir, env=env,
                               stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            self.get_logger().info(f'LeRobot 프로필 → {self.pick_profile} (exit {r.returncode})')
        fb = RunTask.Feedback()
        last = {'line': ''}
        t0 = time.time()
        with open(log_path, 'w') as lf:
            p = subprocess.Popen(cmd, cwd=self.script_dir, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, start_new_session=True)
            with self.lock:
                self.proc = p
            fb.stage, fb.progress = 'start', 0.0
            gh.publish_feedback(fb)
            for line in p.stdout:
                line = line.rstrip()
                lf.write(line + '\n')
                lf.flush()
                print(f'  [{g.type}] {line}', flush=True)
                if line.startswith('@@stage'):
                    parts = line.split()
                    fb.stage = parts[1] if len(parts) > 1 else ''
                    try:
                        fb.progress = float(parts[2]) if len(parts) > 2 else -1.0
                    except ValueError:
                        fb.progress = -1.0
                    gh.publish_feedback(fb)
                elif line.strip():
                    last['line'] = line.strip()
            try:
                rc = p.wait(timeout=self.cancel_wait if gh.is_cancel_requested else None)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGTERM)
                rc = p.wait()
        with self.lock:
            self.proc = None
        dt = time.time() - t0
        if gh.is_cancel_requested:
            gh.canceled()
            res.ok, res.message = False, f'취소됨 ({dt:.0f}s)'
        elif rc == 0:
            gh.succeed()
            res.ok, res.message = True, f'{g.type} 끝 ({dt:.0f}s)'
        else:
            gh.abort()
            res.ok, res.message = False, f'{g.type} 실패 (exit {rc}, {dt:.0f}s): {last["line"][:160]}'
        self.get_logger().info(f'{g.task_id}: {res.message}')
        return res


def main():
    rclpy.init()
    n = TaskRunner()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        with n.lock:
            p = n.proc
        if p is not None and p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
