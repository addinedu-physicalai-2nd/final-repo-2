"""③ 기술층: 왼팔 ACT 집기 (PolicyRun action 서버 ~/run). orchestrator.py 의 Robot.pick 이식.

추론은 교안 패키지 그대로: `ros2 run openarm_lerobot policy <model>` 를 LeRobot 가상환경(venv) 안에서 실행.
  - 이 노드는 시스템 파이썬, policy 는 venv → 프로세스를 나눠서 환경 충돌 없음
  - policy 는 Enter 로 시작, 'q' + Enter 로 정지 → stdin 으로 보냄
  - safety_filter 는 매번 새로 켰다 끔 (own_safety_filter). 컨트롤러 전환 뒤 예전 명령을 붙잡고 있는 문제 방지
  - 왼팔은 forward_position_controller 여야 함 (mission 이 arm_node mode 로 먼저 전환)
자동 정지: 시작 min_run_s 뒤, 팔이 still_s 동안 still_rad 안에서 멈추고 그리퍼 값이 closed_min~max 이면 정지
"""
import os
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from openarm_robot_interfaces.action import PolicyRun

LEFT = [f'openarm_left_joint{i}' for i in range(1, 8)]
FINGER = 'openarm_left_finger_joint1'


class PolicyNode(Node):
    def __init__(self):
        super().__init__('policy_node')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.ws = os.path.expanduser(P('workspace', '~/dev_ws/edu_openarm'))
        self.venv = os.path.expanduser(P('venv', '~/dev_ws/edu_openarm/.venv_lerobot'))
        self.models = P('models_dir', 'outputs/train')
        self.timeout = P('timeout_s', 60.0)
        self.start_delay = P('start_delay_s', 3.0)    # policy 가 모델·카메라를 연 뒤 Enter 를 보낼 때까지
        self.min_run = P('min_run_s', 4.0)
        self.still_s = P('still_s', 1.5)
        self.still_rad = P('still_rad', 0.01)
        self.cmin = P('closed_min', 0.002)
        self.cmax = P('closed_max', 0.015)
        self.own_sf = P('own_safety_filter', True)
        self.sf_cmd = P('safety_filter_cmd', 'ros2 launch openarm_safety safety_filter.launch.py')

        self.cb = ReentrantCallbackGroup()
        self.state = {}
        self.create_subscription(JointState, '/joint_states', self._js, 10, callback_group=self.cb)
        self.busy = threading.Lock()
        ActionServer(self, PolicyRun, '~/run', self.execute, callback_group=self.cb,
                     goal_callback=lambda _: GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.get_logger().info(f'policy_node 준비 (ws {self.ws}, venv {self.venv})')

    def _js(self, m):
        for i, n in enumerate(m.name):
            self.state[n] = m.position[i]

    def _bash(self, cmd, stdin=False):
        sh = f'source "{self.venv}/bin/activate" && source "{self.ws}/install/setup.bash" && exec {cmd}'
        return subprocess.Popen(['bash', '-c', sh], cwd=self.ws, text=True, start_new_session=True,
                                stdin=subprocess.PIPE if stdin else None)

    @staticmethod
    def _kill(p, t=5):
        if p and p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=t)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)

    def execute(self, gh):
        with self.busy:
            return self._run(gh)

    def _run(self, gh):
        g = gh.request
        r = PolicyRun.Result()
        model = f'{self.models}/act_pick_{g.tool}/checkpoints/{g.ckpt or "last"}/pretrained_model'
        if not os.path.isdir(os.path.join(self.ws, model)):
            r.ok, r.state, r.message = False, 'failed', f'모델 없음: {self.ws}/{model}'
            gh.abort()
            return r
        if not os.path.exists(os.path.join(self.venv, 'bin', 'activate')):
            r.ok, r.state, r.message = False, 'failed', f'가상환경 없음: {self.venv}'
            gh.abort()
            return r
        timeout = g.timeout_sec if g.timeout_sec > 0 else self.timeout
        fb = PolicyRun.Feedback()
        sf = p = None
        state, msg = 'done', ''
        try:
            if self.own_sf:
                sf = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec {self.sf_cmd}'],
                                      start_new_session=True)
                time.sleep(2.0)
            self.get_logger().info(f'policy {model}')
            p = self._bash(f'ros2 run openarm_lerobot policy "{model}"', stdin=True)
            t0 = time.time()
            started, t_start, hist = False, None, []
            while p.poll() is None:
                now = time.time()
                f = self.state.get(FINGER, float('nan'))
                fb.elapsed_sec, fb.finger = float(now - t0), float(f)
                fb.phase = 'running' if started else 'starting'
                gh.publish_feedback(fb)
                if gh.is_cancel_requested:
                    state, msg = 'stopped', '취소'
                    break
                if not started and now - t0 > self.start_delay:
                    p.stdin.write('\n')
                    p.stdin.flush()
                    started, t_start = True, now
                    continue
                if started and now - t_start > timeout:
                    # auto_stop 끄면 timeout 까지 돌리는 게 정상 끝
                    state, msg = ('timeout', f'{timeout:.0f}s 초과') if g.auto_stop else ('done', f'{timeout:.0f}s 실행')
                    break
                if started and g.auto_stop and all(j in self.state for j in LEFT):
                    hist.append((now, np.array([self.state[j] for j in LEFT]), f))
                    hist = [h for h in hist if h[0] > now - self.still_s]
                    if now - t_start > self.min_run and len(hist) >= 10:
                        qs = np.array([h[1] for h in hist])
                        if float(np.max(qs.max(0) - qs.min(0))) < self.still_rad and self.cmin < f < self.cmax:
                            msg = f'잡은 채 정지 감지 (finger={f:.4f})'
                            break
                time.sleep(0.03)
            else:
                state, msg = 'failed', f'policy 가 먼저 끝남 (exit {p.returncode})'
        finally:
            if p and p.poll() is None:
                try:
                    fb.phase = 'stopping'
                    gh.publish_feedback(fb)
                    p.stdin.write('q\n')
                    p.stdin.flush()
                    p.wait(timeout=10)
                except Exception:  # noqa: BLE001
                    self._kill(p)
            self._kill(sf)
        r.finger = float(self.state.get(FINGER, float('nan')))
        r.state, r.message = state, msg
        r.ok = state == 'done'
        self.get_logger().info(f'policy 끝: {state} {msg} finger={r.finger:.4f}')
        if state == 'stopped':
            gh.canceled()
        elif r.ok:
            gh.succeed()
        else:
            gh.abort()
        return r


def main():
    rclpy.init()
    n = PolicyNode()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
