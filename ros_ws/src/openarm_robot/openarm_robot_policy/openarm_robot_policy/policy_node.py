"""③ 기술층: 왼팔 ACT 집기 (PolicyRun action 서버 ~/run). orchestrator.py 의 Robot.pick 이식.
 
추론: policy_server (edu_openarm/policy_server.py, oa_nodes 가 같이 띄움) 에 토픽으로 시작/정지 → Enter 없음.
  서버가 카메라·모델을 들고 있어서 매번 로딩 안 함. 서버 상태가 안 보이면(use_server false 이거나 안 떠 있음) 예전 방식:
교안 패키지 그대로: `ros2 run openarm_lerobot policy <model>` 를 LeRobot 가상환경(venv) 안에서 실행.
  - 이 노드는 시스템 파이썬, policy 는 venv → 프로세스를 나눠서 환경 충돌 없음
  - policy 는 Enter 로 시작, 'q' + Enter 로 정지 → stdin 으로 보냄
  - Enter 는 policy 가 'Enter: 실행' 안내를 낸 뒤 enter_grace_s 뒤에 보냄 (출력을 읽어서 판단).
    '실행할 수 없습니다'(아직 /joint_states 등 못 받음)면 1s 뒤 다시 Enter, 최대 enter_retry 번.
    안내가 start_delay_s 안에 안 나오면 예전처럼 그냥 보냄
  - safety_filter 는 매번 새로 켰다 끔 (own_safety_filter). 컨트롤러 전환 뒤 예전 명령을 붙잡고 있는 문제 방지
  - 왼팔은 forward_position_controller 여야 함 (mission 이 arm_node mode 로 먼저 전환)
자동 정지 (시작 min_run_s 뒤):
  - 끝 자세가 저장돼 있으면 (자세 파일의 <end_pose_prefix><tool>, 예: left_pick_end_hammer)
    그리퍼 값이 closed_min~max 에 grip_hold_s 이상 있고 + 왼팔 관절이 끝 자세에서 end_tol_deg 안이면 정지
    (그리퍼는 고리에서 빼기 전에 닫히므로 "뺀 자세 도착"을 같이 봄. ACT 끝의 미세 떨림과 무관)
  - 없으면: 팔이 still_s 동안 still_rad 안에서 멈추고 그리퍼 값이 closed_min~max 이면 정지
"""
import json
import os
import signal
import subprocess
import threading
import time
 
import numpy as np
import rclpy
import yaml
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
 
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
        self.start_delay = P('start_delay_s', 3.0)    # 'Enter: 실행' 안내가 이 시간 안에 안 나오면 그냥 Enter
        self.enter_grace = P('enter_grace_s', 1.0)    # 안내가 나온 뒤 Enter 까지 (구독 연결 여유)
        self.enter_retry = P('enter_retry', 10)       # '실행할 수 없습니다' 면 다시 누를 횟수
        self.min_run = P('min_run_s', 4.0)
        self.still_s = P('still_s', 1.5)
        self.still_rad = P('still_rad', 0.01)
        self.cmin = P('closed_min', 0.002)
        self.cmax = P('closed_max', 0.015)
        self.poses_file = os.path.expanduser(P('poses_file', '~/openarm_poses.yaml'))
        self.end_prefix = P('end_pose_prefix', 'left_pick_end_')
        self.end_tol = np.radians(P('end_tol_deg', 8.0))
        self.grip_hold = P('grip_hold_s', 1.0)
        # 보완: 잡은 채(grip_hold+1s) 팔이 멈췄고 끝 자세에서 end_tol_loose 안이면 정지 (손끝 보정으로 끝 자세가 조금 달라질 때)
        self.end_tol_loose = np.radians(P('end_tol_loose_deg', 25.0))
        self.still_rad2 = P('still_rad_loose', 0.03)
        self.still_s2 = P('still_s_loose', 1.5)
        self.own_sf = P('own_safety_filter', True)
        self.sf_cmd = P('safety_filter_cmd', 'ros2 launch openarm_safety safety_filter.launch.py')
        # 손끝 보정 (ee_shift.py): 실행마다 다시 읽음 → ros2 param set /policy_node ee_dx_cm 1.5
        for k in ('ee_dx_cm', 'ee_dy_cm', 'ee_dz_cm'):
            P(k, 0.0)
        P('ee_x_on', -1.0)
        P('ee_x_full', -1.0)
        P('ee_shift_script', '~/dev_ws/edu_openarm/ee_shift.py')
 
        self.use_server = P('use_server', True)               # policy_server 로 실행 (Enter 없음)
        self.server_profile = P('server_profile', 'left')     # lerobot_profiles/<이름>.yaml (왼팔 top+손목)
        self.server_start_timeout = P('server_start_timeout_s', 60.0)  # 모델이 안 올라가 있으면 올리는 시간 포함

        self.cb = ReentrantCallbackGroup()
        self.state = {}
        self.ps, self.ps_t = {}, 0.0
        self.create_subscription(String, '/policy_server/status', self._ps_status, 5, callback_group=self.cb)
        self.ps_pub = self.create_publisher(String, '/policy_server/cmd', 50)
        self.create_subscription(JointState, '/joint_states', self._js, 10, callback_group=self.cb)
        self.busy = threading.Lock()
        ActionServer(self, PolicyRun, '~/run', self.execute, callback_group=self.cb,
                     goal_callback=lambda _: GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.get_logger().info(f'policy_node 준비 (ws {self.ws}, venv {self.venv})')
 
    def _ps_status(self, m):
        try:
            self.ps, self.ps_t = json.loads(m.data), time.time()
        except ValueError:
            pass

    def _ps_send(self, **c):
        self.ps_pub.publish(String(data=json.dumps(c)))

    def _ps_ok(self, wait=2.0):
        t0 = time.time()
        while time.time() - t0 < wait:
            if time.time() - self.ps_t < 1.0:
                return True
            time.sleep(0.05)
        return False

    def _js(self, m):
        for i, n in enumerate(m.name):
            self.state[n] = m.position[i]
 
    def _end_pose(self, tool):
        """자세 파일의 <end_pose_prefix><tool> 왼팔 관절 7개. 없으면 None (멈춤 판정으로)."""
        name = f'{self.end_prefix}{tool}'
        try:
            with open(self.poses_file) as f:
                p = (yaml.safe_load(f) or {}).get(name)
        except OSError:
            return name, None
        if not p or p.get('arm', 'left') != 'left' or len(p.get('positions', [])) < 7:
            return name, None
        return name, np.array(p['positions'][:7], dtype=float)
 
    def _bash(self, cmd, stdin=False):
        # PYTHONUNBUFFERED: 파이프로 받아도 policy 출력(시작 안내 등)이 바로 찍히게
        sh = f'source "{self.venv}/bin/activate" && source "{self.ws}/install/setup.bash" && exec env PYTHONUNBUFFERED=1 {cmd}'
        return subprocess.Popen(['bash', '-c', sh], cwd=self.ws, text=True, start_new_session=True,
                                stdin=subprocess.PIPE if stdin else None,
                                stdout=subprocess.PIPE if stdin else None,
                                stderr=subprocess.STDOUT if stdin else None)

    @staticmethod
    def _watch(p, flags):
        """policy 출력을 그대로 찍으면서 상태 표시: ready(Enter 안내) / running(실행 중) / refused(실행할 수 없음)"""
        for line in p.stdout:
            print(line.rstrip(), flush=True)
            if 'Enter: 실행' in line:
                flags['ready'] = flags.get('ready') or time.time()
            if '실행할 수 없' in line:
                flags['refused'] = True
            elif '실행 중' in line:
                flags['running'] = True
 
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
        end_name, end_q = self._end_pose(g.tool)
        self.get_logger().info(
            f'자동 정지: {end_name} 도착 + 잡기 {self.grip_hold:.1f}s (허용 {np.degrees(self.end_tol):.1f}°)'
            if end_q is not None else f'자동 정지: {end_name} 없음 → 팔 멈춤 판정 (still_rad {self.still_rad})')
        fb = PolicyRun.Feedback()
        sf = p = ee = None
        srv = False
        state, msg = 'done', ''
        try:
            gp = lambda k: self.get_parameter(k).value  # noqa: E731
            d = [gp('ee_dx_cm'), gp('ee_dy_cm'), gp('ee_dz_cm')]
            use_ee = any(abs(v) > 1e-6 for v in d) and self.own_sf
            sf_cmd = self.sf_cmd
            if use_ee:
                # 정책 → /safety_filter/command → ee_shift → /ee_shift/out → safety_filter(구독 토픽만 바꿔서 직접 실행)
                sf_cmd = ('ros2 run openarm_safety safety_filter --ros-args --params-file '
                          '"$(ros2 pkg prefix openarm_safety)/share/openarm_safety/config/safety_filter.yaml" '
                          '-r /safety_filter/command:=/ee_shift/out')
                xo, xf = gp('ee_x_on'), gp('ee_x_full')
                ee_cmd = (f'/usr/bin/python3 "{os.path.expanduser(gp("ee_shift_script"))}" --in-topic /safety_filter/command '
                          f'--out-topic /ee_shift/out --dx {d[0]} --dy {d[1]} --dz {d[2]} --tool "{g.tool}"'
                          + (f' --x-on {xo}' if xo > 0 else '') + (f' --x-full {xf}' if xf > 0 else ''))
                self.get_logger().info(f'손끝 보정 켬: {d} cm — {ee_cmd}')
                ee = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec env PYTHONUNBUFFERED=1 {ee_cmd}'],
                                      start_new_session=True)
            if self.own_sf:
                sf = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec {sf_cmd}'],
                                      start_new_session=True)
                time.sleep(2.0)
            if use_ee and ee.poll() is not None:
                self.get_logger().error('ee_shift 가 바로 꺼짐 (위 로그 확인) → 보정 없이 원래 safety_filter 로 진행')
                self._kill(sf)
                sf = subprocess.Popen(['bash', '-c', f'source "{self.ws}/install/setup.bash" && exec {self.sf_cmd}'],
                                      start_new_session=True)
                time.sleep(2.0)
            srv = self.use_server and self._ps_ok()
            run_id = f'pn{int(time.time() * 1000) % 10**9}'
            if srv:
                self.get_logger().info(f'policy_server 로 실행: {model} [{self.server_profile}] run {run_id}')
                self._ps_send(cmd='start', model=os.path.join(self.ws, model), profile=self.server_profile, run=run_id)
            else:
                if self.use_server:
                    self.get_logger().warn('policy_server 상태가 안 보임 → 예전 방식 (policy 새로 켜고 Enter)')
                self.get_logger().info(f'policy {model}')
                p = self._bash(f'ros2 run openarm_lerobot policy "{model}"', stdin=True)
                flags = {}
                threading.Thread(target=self._watch, args=(p, flags), daemon=True).start()
            t0 = time.time()
            t_alive = t_sent = t0
            started, t_start, hist, grip_since = False, None, [], None
            pressed, n_press = None, 0
            while (time.time() - self.ps_t < 2.0) if srv else (p.poll() is None):
                now = time.time()
                if srv and now - t_alive > 0.3:
                    self._ps_send(cmd='alive', run=run_id)
                    t_alive = now
                f = self.state.get(FINGER, float('nan'))
                fb.elapsed_sec, fb.finger = float(now - t0), float(f)
                fb.phase = 'running' if started else 'starting'
                gh.publish_feedback(fb)
                if gh.is_cancel_requested:
                    state, msg = 'stopped', '취소'
                    break
                if srv:
                    ps = self.ps
                    mine = ps.get('run') == run_id
                    if not started:
                        got = ps.get('last_run') == run_id
                        if mine and ps.get('state') == 'running':
                            started, t_start = True, now
                            self.get_logger().info(f'policy 실행 시작 ({now - t0:.1f}s): {ps.get("msg", "")}')
                        elif got and not mine:
                            state, msg = 'failed', f'policy_server 가 시작 안 함: {ps.get("msg", "")}'
                            break
                        elif not got and now - t_sent > 2.0:     # 아직 못 받음 (앞 작업 중일 수도) → 다시 보냄
                            self._ps_send(cmd='start', model=os.path.join(self.ws, model), profile=self.server_profile, run=run_id)
                            t_sent = now
                        if not started and now - t0 > self.server_start_timeout:
                            state, msg = 'failed', f'policy_server 시작 {self.server_start_timeout:.0f}s 초과 ({ps.get("state")}: {ps.get("msg", "")})'
                            break
                        time.sleep(0.03)
                        continue
                    if not (mine and ps.get('state') == 'running'):
                        state, msg = 'failed', f'policy_server 가 멈춤: {ps.get("msg", "")}'
                        break
                elif not started:
                    if pressed is None:
                        rd = flags.get('ready')
                        if (rd and now - rd > self.enter_grace) or (not rd and now - t0 > self.start_delay):
                            if not rd:
                                self.get_logger().warn(f"{self.start_delay:.0f}s 안에 'Enter: 실행' 안내 없음 → 그냥 Enter")
                            p.stdin.write('\n')
                            p.stdin.flush()
                            pressed, n_press = now, n_press + 1
                            flags['refused'] = False
                    elif flags.get('running'):
                        started, t_start = True, now
                        self.get_logger().info(f'policy 실행 시작 (Enter {n_press}번)')
                    elif flags.get('refused'):
                        if n_press > self.enter_retry:
                            state, msg = 'failed', f'policy 가 실행을 거부함 (Enter {n_press}번, 위 출력 확인)'
                            break
                        if now - pressed > 1.0:
                            self.get_logger().warn(f'policy 가 아직 실행 못 함 → 1s 뒤 Enter 다시 ({n_press}/{self.enter_retry})')
                            pressed = None
                    elif now - pressed > 3.0:
                        # '실행 중' 문구가 없는 버전 대비: 거부도 없으면 시작한 것으로
                        started, t_start = True, pressed
                    time.sleep(0.03)
                    continue
                if started and now - t_start > timeout:
                    # auto_stop 끄면 timeout 까지 돌리는 게 정상 끝
                    state, msg = ('timeout', f'{timeout:.0f}s 초과') if g.auto_stop else ('done', f'{timeout:.0f}s 실행')
                    break
                if started and g.auto_stop and end_q is not None and all(j in self.state for j in LEFT):
                    qn = np.array([self.state[j] for j in LEFT])
                    err = float(np.max(np.abs(qn - end_q)))
                    gripped = self.cmin < f < self.cmax
                    grip_since = (grip_since or now) if gripped else None
                    self.get_logger().info(f'{end_name} 까지 {np.degrees(err):.1f}°, finger {f:.4f}',
                                           throttle_duration_sec=1.0)
                    if (now - t_start > self.min_run and grip_since and now - grip_since >= self.grip_hold
                            and err < self.end_tol):
                        msg = f'{end_name} 도착 + 잡기 유지 (오차 {np.degrees(err):.1f}°, finger={f:.4f})'
                        break
                    hist.append((now, qn, f))
                    hist = [h for h in hist if h[0] > now - self.still_s2]
                    if (now - t_start > self.min_run and grip_since and now - grip_since >= self.grip_hold + 1.0
                            and err < self.end_tol_loose and len(hist) >= 10):
                        mv = float(np.max(np.ptp(np.array([h[1] for h in hist]), axis=0)))
                        if mv < self.still_rad2:
                            msg = (f'잡은 채 멈춤 (끝 자세까지 {np.degrees(err):.1f}° < {np.degrees(self.end_tol_loose):.0f}°, '
                                   f'움직임 {np.degrees(mv):.1f}°, finger={f:.4f})')
                            break
                elif started and g.auto_stop and all(j in self.state for j in LEFT):
                    hist.append((now, np.array([self.state[j] for j in LEFT]), f))
                    hist = [h for h in hist if h[0] > now - self.still_s]
                    if now - t_start > self.min_run and len(hist) >= 10:
                        qs = np.array([h[1] for h in hist])
                        if float(np.max(qs.max(0) - qs.min(0))) < self.still_rad and self.cmin < f < self.cmax:
                            msg = f'잡은 채 정지 감지 (finger={f:.4f})'
                            break
                time.sleep(0.03)
            else:
                state, msg = 'failed', ('policy_server 상태 끊김 (꺼졌나?)' if srv
                                        else f'policy 가 먼저 끝남 (exit {p.returncode})')
        finally:
            if srv:
                fb.phase = 'stopping'
                gh.publish_feedback(fb)
                for _ in range(3):
                    self._ps_send(cmd='stop', run=run_id)
                    time.sleep(0.05)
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
            self._kill(ee)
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
 
