#!/usr/bin/env python3
"""오른팔 걸기(hang) ACT 데모 — 명령 하나, 컨트롤러 전환은 처음 한 번만.

  처음 한 번: LeRobot 설정 오른팔로, 왼팔 JTC / 오른팔 forward (이미 그 상태면 전환 안 함),
             safety_filter + policy 로딩 (사이클마다 다시 안 띄움)
  사이클마다: forward 경로로 right_hang_start 이동 + 그리퍼 열기 → 공구 넣고 Enter → 그리퍼 닫기
             → Enter → policy 실행 → 끝 판정 → policy 일시정지 → (다음 사이클 시작 자세로)
  끝 판정 (시작·끝 자세가 비슷하게 녹화돼도 되게):
     그리퍼가 열린 뒤 --open-hold 초 지나고, right_standby 나 시작 자세 --end-tol-deg 안   또는
     그리퍼가 열린 뒤 --after-open-s 초 지남 (걸고 놓으면 끝. 뒤로 빼는 건 이 스크립트가 함)
  마지막: policy·필터 끄고 오른팔 JTC 로 잠금 (--keep-fwd 면 forward 그대로)

  python3 hang_demo.py                    # hammer 한 번
  python3 hang_demo.py --cycles 3
"""
import argparse
import csv
import datetime
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

p = argparse.ArgumentParser()
p.add_argument('--tool', default='hammer')
p.add_argument('--ckpt', default='last')
p.add_argument('--model', default='')
p.add_argument('--cycles', type=int, default=1)
p.add_argument('--start', default='right_hang_start', help='right_hang_start_<tool> 이 있으면 그걸 씀')
p.add_argument('--end', default='right_standby')
p.add_argument('--poses', default='~/openarm_poses.yaml')
p.add_argument('--ws', default='~/dev_ws/edu_openarm')
p.add_argument('--venv', default='~/dev_ws/edu_openarm/.venv_lerobot')
p.add_argument('--sf-cmd', default='ros2 launch openarm_safety safety_filter.launch.py')
p.add_argument('--vel', type=float, default=0.3, help='자세 이동 최대 관절 속도 rad/s')
p.add_argument('--open', type=float, default=0.042)
p.add_argument('--close', type=float, default=0.005,
               help='공구 쥘 그리퍼 명령. 저장 자세의 실측값(공구에 막힌 값)을 보내면 힘이 안 들어가서, 그보다 더 닫힌 값을 보냄')
p.add_argument('--load-timeout', type=float, default=60.0)
p.add_argument('--timeout', type=float, default=60.0)
p.add_argument('--min-run', type=float, default=3.0)
p.add_argument('--open-min', type=float, default=0.03, help='이보다 크면 그리퍼 열림 (놓음)')
p.add_argument('--open-rel', type=float, default=0.008, help='실행 중 가장 닫힌 값보다 이만큼 더 열리면 놓음으로 봄')
p.add_argument('--away-deg', type=float, default=30.0, help='시작 자세에서 이만큼 멀어졌다가 돌아와 멈추면 끝 (그리퍼 무관)')
p.add_argument('--log', default='~/openarm_logs/hang_test.csv', help='사이클 기록 (빈 문자열이면 안 씀)')
p.add_argument('--after-open-s', type=float, default=12.0, help='놓은 뒤 이만큼 지나면 끝 (0 = 안 씀)')
p.add_argument('--end-tol-deg', type=float, default=15.0, help='놓은 뒤 시작 자세/standby 이 안 + 멈춤 → 끝')
p.add_argument('--still-s', type=float, default=1.0)
p.add_argument('--still-deg', type=float, default=2.0)
p.add_argument('--keep-fwd', action='store_true')
p.add_argument('--wait-file', default='', help='policy 를 먼저 띄워 두고 이 파일이 생길 때까지 기다린 뒤 시작 (take_to_hang 이 씀)')
p.add_argument('--wait-pid', type=int, default=0, help='기다리는 동안 이 프로세스가 끝나면 그만둠')
p.add_argument('--holding', action='store_true', help='이미 공구를 쥔 채 right_hang_start 에 있음 (take_to_hang 뒤): 그리퍼 열기·공구 넣기·닫기 생략, 한 번만')
# ---- 시나리오 2 전체: AMR 위 공구 집기(take ACT) → right_hang_start → 걸기(hang ACT)
p.add_argument('--take', action='store_true', help='집기 ACT 부터 (act_take_<tool>)')
p.add_argument('--take-model', default='')
p.add_argument('--take-ckpt', default='last')
p.add_argument('--take-start', default='right_take_start', help='없으면 --end(right_standby) 에서 시작')
p.add_argument('--take-end', default='right_take_end', help='_<tool> 붙은 자세가 있으면 끝 판정에 씀 (없으면 잡고 멈춤)')
p.add_argument('--via', default='right_take_via', help='집은 뒤 hang 준비 자세 가기 전 거칠 자세 (_<tool> 우선, 없으면 바로)')
p.add_argument('--take-timeout', type=float, default=40.0)
p.add_argument('--grip-max', type=float, default=0.02, help='이보다 작으면 그리퍼 닫힘(잡음)')
p.add_argument('--grip-hold', type=float, default=1.0)
p.add_argument('--squeeze', type=float, default=0.004, help='집은 뒤 붙잡을 때 실측보다 이만큼 더 닫아서 힘 유지')
p.add_argument('--keep-profile', action='store_true')
p.add_argument('--auto', action='store_true', help='main 명령 hang_tool: 묻는 것 없이 한 번 (고리 상황 0, take 실패면 걸기 안 함), 성공이면 exit 0')
p.add_argument('--take-profile', default='right', help='take 단계 LeRobot 프로필 (lerobot_profiles/<이름>.yaml, top=ABKO). 없으면 안 바꿈')
p.add_argument('--no-server', action='store_true', help='policy_server 안 쓰고 예전처럼 policy 를 새로 켜서 Enter')
p.add_argument('--hang-profile', default='right_hang', help='hang 단계 LeRobot 프로필 (top=HCAM). 없으면 안 바꿈')
a = p.parse_args()

WS = os.path.expanduser(a.ws)
VENV = os.path.expanduser(a.venv)
R = [f'openarm_right_joint{i}' for i in range(1, 8)]
FIN = 'openarm_right_finger_joint1'
LR_YAML = f'{WS}/src/openarm_lerobot/config/lerobot.yaml'


def sh(cmd, check=True):
    r = subprocess.run(['bash', '-c', f'source "{WS}/install/setup.bash" 2>/dev/null; {cmd}'], cwd=WS)
    if check and r.returncode != 0:
        raise RuntimeError(f'실패: {cmd}')


def load_pose(name):
    pz = (yaml.safe_load(open(os.path.expanduser(a.poses))) or {}).get(name)
    if not pz:
        return None, None
    if pz.get('arm') != 'right':
        sys.exit(f"'{name}' 가 arm: {pz.get('arm')} 로 저장됨 (오른팔 자세여야 함)")
    v = pz['positions']
    return np.array(v[:7], dtype=float), (float(v[7]) if len(v) > 7 else None)


def lr_arm():
    try:
        return (yaml.safe_load(open(LR_YAML)) or {}).get('arm')
    except OSError:
        return None


def kill(proc, t=5):
    if proc and proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=t)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass


class Demo(Node):
    def __init__(self):
        super().__init__('hang_demo')
        self.q = {}
        self.create_subscription(JointState, '/joint_states', lambda m: self.q.update(zip(m.name, m.position)), 10)
        self.cmd_pub = self.create_publisher(JointState, '/safety_filter/command', 10)
        self.lc = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.sc = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.hold_q, self.hold_f, self.hold_on = None, None, False
        threading.Thread(target=self._hold_loop, daemon=True).start()

    def spin(self, t=0.05):
        rclpy.spin_once(self, timeout_sec=t)

    def wait(self, fut, t=10.0):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=t)
        if not fut.done():
            raise RuntimeError('응답 시간 초과')
        return fut.result()

    def cur(self):
        for _ in range(20):
            self.spin()
        t0 = time.time()      # 처음엔 /joint_states 연결(discovery)에 1~2초 걸림
        while not all(j in self.q for j in R) and time.time() - t0 < 10.0:
            self.spin(0.1)
        if not all(j in self.q for j in R):
            raise RuntimeError('/joint_states 에 오른팔 관절이 없음 (bringup 확인)')
        return np.array([self.q[j] for j in R]), float(self.q.get(FIN, a.open))

    # ---- 컨트롤러: 서비스 직접 호출 (ros2 CLI 보다 빠름), 이미 그 상태면 아무것도 안 함
    def ensure(self, arm, mode):
        on = f'{arm}_{"forward_position" if mode == "fwd" else "joint_trajectory"}_controller'
        off = f'{arm}_{"joint_trajectory" if mode == "fwd" else "forward_position"}_controller'
        if not self.lc.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('controller_manager 없음')
        st = {c.name: c.state for c in self.wait(self.lc.call_async(ListControllers.Request())).controller}
        if st.get(on) == 'active' and st.get(off) != 'active':
            print(f'  {arm}: 이미 {mode}')
            return
        if on not in st or st[on] == 'unconfigured':
            print(f'  {arm}: {on} 준비 안 됨 → oa_mode 로 전환')
            sh(f'bash "{WS}/oa_mode.sh" {arm} {mode}')
            return
        r = SwitchController.Request()
        r.activate_controllers = [on]
        r.deactivate_controllers = [off] if st.get(off) == 'active' else []
        r.strictness = SwitchController.Request.STRICT
        r.activate_asap = True
        if not self.wait(self.sc.call_async(r)).ok:
            raise RuntimeError(f'{arm} {mode} 전환 실패')
        print(f'  {arm}: → {mode}')

    # ---- forward 경로로 붙잡기·이동 (safety_filter 로 50 Hz)
    def _hold_loop(self):
        while True:
            if self.hold_on and self.hold_q is not None:
                m = JointState()
                m.header.stamp = self.get_clock().now().to_msg()
                m.name = R + [FIN]
                m.position = [float(v) for v in self.hold_q] + [float(self.hold_f)]
                self.cmd_pub.publish(m)
            time.sleep(1 / 50)

    def hold_here(self):
        q, f = self.cur()
        self.hold_q, self.hold_f, self.hold_on = q, f, True

    def move(self, target, f, label):
        q0, f0 = self.hold_q.copy(), self.hold_f
        dmax = float(np.max(np.abs(target - q0)))
        T = max(1.5, dmax / a.vel)
        print(f'  → {label}: 최대 {math.degrees(dmax):.1f}°, {T:.1f}s')
        t0 = time.time()
        while True:
            s = min(1.0, (time.time() - t0) / T)
            u = s * s * (3 - 2 * s)
            self.hold_q = q0 + (target - q0) * u
            self.hold_f = f0 + (f - f0) * u
            self.spin(0.02)
            if s >= 1.0:
                break
        t1 = time.time()
        while time.time() - t1 < 0.5:
            self.spin(0.02)
        q, _ = self.cur()
        err = float(np.max(np.abs(q - target)))
        if err > math.radians(3):
            print(f'    (도착 오차 {math.degrees(err):.1f}°)')

    def grip(self, f, label, ramp=0.6):
        print(f'  → 그리퍼 {label} {f:.3f}')
        f0 = self.hold_f
        for k in range(1, 13):
            self.hold_f = f0 + (f - f0) * k / 12
            time.sleep(ramp / 12)
        t0 = time.time()
        while time.time() - t0 < 0.8:
            self.spin()
        print(f'    그리퍼 실측 {self.q.get(FIN, float("nan")):.4f}')


class Policy:
    """교안 policy 를 한 번 띄워 두고 Enter 로 실행·일시정지. 출력은 그대로 보여 주면서 상태를 읽음."""

    def __init__(self, model):
        self.p = subprocess.Popen(
            ['bash', '-c', f'source "{VENV}/bin/activate" && source "{WS}/install/setup.bash" && '
             f'exec env PYTHONUNBUFFERED=1 ros2 run openarm_lerobot policy "{model}"'],
            cwd=WS, text=True, start_new_session=True, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.ready, self.running = False, False
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            print(f'    [policy] {line.rstrip()}', flush=True)
            if 'Enter: 실행' in line:
                self.ready, self.running = True, False
            elif '실행 중' in line:
                self.running = True
            elif '멈췄습니다' in line:
                self.running = False

    def alive(self):
        return self.p.poll() is None

    def press(self):
        self.p.stdin.write('\n')
        self.p.stdin.flush()

    def wait_state(self, running, t=3.0):
        t0 = time.time()
        while time.time() - t0 < t and self.running != running and self.alive():
            time.sleep(0.02)
        return self.running == running

    def quit(self):
        if self.alive():
            try:
                self.p.stdin.write('q\n')
                self.p.stdin.flush()
                self.p.wait(timeout=10)
            except Exception:  # noqa: BLE001
                kill(self.p)


class ServerPolicy:
    """policy_server 로 실행·정지 (Enter 없음, 카메라·모델은 서버가 들고 있음). Policy 와 같은 모양."""
    st, st_t, pub, node = {}, 0.0, None, None

    @classmethod
    def _init(cls):
        if cls.node is not None:
            return
        from rclpy.executors import SingleThreadedExecutor
        n = rclpy.create_node('hang_demo_ps')

        def cb(m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            if d.get('msg') and d.get('msg') != cls.st.get('msg'):
                print(f'    [policy_server] {d.get("state")}: {d.get("msg")}', flush=True)
            cls.st, cls.st_t = d, time.time()
        n.create_subscription(String, '/policy_server/status', cb, 5)
        cls.pub = n.create_publisher(String, '/policy_server/cmd', 50)
        ex = SingleThreadedExecutor()
        ex.add_node(n)
        def spin():
            try:
                ex.spin()
            except Exception:  # noqa: BLE001  (끝날 때 rclpy shutdown 과 겹치는 것 무시)
                pass
        threading.Thread(target=spin, daemon=True).start()
        cls.node = n

    @classmethod
    def available(cls, wait=6.0):      # 새 프로세스는 DDS 로 서버를 찾는 데 몇 초 걸릴 수 있음
        cls._init()
        t0 = time.time()
        while time.time() - t0 < wait:
            if time.time() - cls.st_t < 1.0:
                return True
            time.sleep(0.05)
        return False

    @classmethod
    def send(cls, **c):
        cls.pub.publish(String(data=json.dumps(c)))

    def __init__(self, model, profile):
        self.model, self.profile = model, profile
        self.key = os.path.realpath(model)
        self.run, self.closed = '', False
        self.p = type('P', (), {'returncode': 'policy_server'})()
        print(f'  policy_server: {model} [{profile or "lerobot.yaml"}] 준비 요청')
        self.send(cmd='load', model=model, profile=profile)
        threading.Thread(target=self._alive_loop, daemon=True).start()

    def _alive_loop(self):
        while not self.closed:
            if self.run:
                self.send(cmd='alive', run=self.run)
            time.sleep(0.3)

    @property
    def ready(self):
        return self.key in self.st.get('loaded', [])

    @property
    def running(self):
        return bool(self.run) and self.st.get('run') == self.run and self.st.get('state') == 'running'

    def alive(self):
        return time.time() - self.st_t < 2.0

    def press(self):
        if self.running:
            self.send(cmd='stop', run=self.run)
            self.run = ''
        else:
            self.run = f'hd{int(time.time() * 1000) % 10**9}'
            self.send(cmd='start', model=self.model, profile=self.profile, run=self.run)

    def wait_state(self, running, t=3.0):
        t = max(t, 20.0) if running else t
        t0 = t_sent = time.time()
        while time.time() - t0 < t and self.alive():
            if self.running == running:
                return True
            if running:
                if self.st.get('last_run') == self.run and self.st.get('run') != self.run:
                    return False                          # 서버가 거부 (메시지는 위 [policy_server])
                if self.st.get('last_run') != self.run and time.time() - t_sent > 2.0:
                    self.send(cmd='start', model=self.model, profile=self.profile, run=self.run)
                    t_sent = time.time()
            time.sleep(0.02)
        return self.running == running

    def quit(self):
        if self.run:
            for _ in range(3):
                self.send(cmd='stop', run=self.run)
                time.sleep(0.05)
        self.run, self.closed = '', True


def make_policy(model, profile):
    """policy_server 가 떠 있으면 그걸로 (Enter 없음), 아니면 예전처럼 policy 를 새로 띄움."""
    if not a.no_server and ServerPolicy.available():
        prof = profile if profile and os.path.exists(f'{WS}/lerobot_profiles/{profile}.yaml') else ''
        return ServerPolicy(model, prof)
    if not a.no_server:
        print('  policy_server 상태가 6s 안에 안 보임 → 예전 방식 (policy 새로 켜고 Enter).'
              ' 서버가 떠 있으면 카메라를 서버가 잡고 있어서 실패함 → ROS_DOMAIN_ID·oa_nodes 확인')
    return Policy(model)


def run_once(n, pol, refs):
    """policy 실행 → 끝 판정 → 일시정지. (성공?, 메시지, 시간)"""
    n.hold_on = False
    pol.press()
    if not pol.wait_state(True):
        n.hold_here()
        return False, 'policy 가 실행 상태가 안 됨 (위 [policy] 출력 확인)', 0.0
    t_start = time.time()
    print('  ▶ policy 실행')
    msg, ok, released, last_log, hist = '', False, None, 0.0, []
    f_min, away_at, start_key = 9.9, None, next(iter(refs))
    try:
        while pol.alive():
            n.spin(0.03)
            now = time.time()
            el = now - t_start
            if not pol.running:
                msg = 'policy 가 스스로 멈춤 (입력 끊김?)'
                break
            if el > a.timeout:
                msg = f'timeout {a.timeout:.0f}s'
                break
            if not all(j in n.q for j in R):
                continue
            qn = np.array([n.q[j] for j in R])
            f = n.q.get(FIN, float('nan'))
            errs = {k: float(np.max(np.abs(qn - v))) for k, v in refs.items()}
            near = min(errs, key=errs.get)
            f_min = min(f_min, f)
            if away_at is None and errs[start_key] > math.radians(a.away_deg):
                away_at = el
            if released is None and el > a.min_run and (f > a.open_min or f > f_min + a.open_rel):
                released = now
                print(f'    ✓ 놓음 감지 ({el:.1f}s, finger {f:.4f}) → 돌아와서 멈추면 끝')
            hist.append((now, qn))
            hist = [h for h in hist if h[0] > now - a.still_s]
            mv = float(np.max(np.ptp(np.array([h[1] for h in hist]), axis=0))) if len(hist) > 5 else 9.9
            if now - last_log > 1.0:
                print(f'    {el:5.1f}s  finger {f:.4f}{" (놓음 후)" if released else ""}  움직임 {math.degrees(mv):.1f}°  '
                      + '  '.join(f'{k} {math.degrees(v):.0f}°' for k, v in errs.items()))
                last_log = now
            if released is None and away_at is None:
                continue
            if errs[near] < math.radians(a.end_tol_deg) and mv < math.radians(a.still_deg):
                msg, ok = (f'{"놓고" if released else "다녀와서"} {near} 근처에서 멈춤 '
                           f'({math.degrees(errs[near]):.1f}°)'), True
                break
            if released and a.after_open_s > 0 and now - released >= a.after_open_s:
                msg, ok = f'놓고 {now - released:.1f}s 지남 → 끝', True
                break
        else:
            msg = f'policy 꺼짐 (exit {pol.p.returncode})'
    except KeyboardInterrupt:
        msg = 'Ctrl+C 로 중단'
    n.hold_here()                 # 지금 자리에서 바로 붙잡고
    if pol.alive() and pol.running:
        pol.press()               # policy 일시정지 (모델은 올라가 있는 그대로)
        pol.wait_state(False)
    n.last_release = (released - t_start) if released else None
    return ok, msg, time.time() - t_start


def run_take(n, pol, start_q, end_q):
    """집기 ACT 실행 → 잡고(그리퍼 닫힘 유지) 끝 자세 근처 or 멀어진 뒤 멈춤 → 일시정지."""
    n.hold_on = False
    pol.press()
    if not pol.wait_state(True):
        n.hold_here()
        return False, 'take policy 가 실행 상태가 안 됨', 0.0
    t_start = time.time()
    print('  ▶ take policy 실행')
    msg, ok, closed_since, away, last_log, hist = '', False, None, False, 0.0, []
    try:
        while pol.alive():
            n.spin(0.03)
            now = time.time()
            el = now - t_start
            if not pol.running:
                msg = 'policy 가 스스로 멈춤'
                break
            if el > a.take_timeout:
                msg = f'timeout {a.take_timeout:.0f}s'
                break
            if not all(j in n.q for j in R):
                continue
            qn = np.array([n.q[j] for j in R])
            f = n.q.get(FIN, float('nan'))
            e_start = float(np.max(np.abs(qn - start_q)))
            e_end = float(np.max(np.abs(qn - end_q))) if end_q is not None else None
            away = away or e_start > math.radians(a.away_deg)
            closed = f < a.grip_max
            closed_since = (closed_since or now) if closed else None
            hist.append((now, qn))
            hist = [h for h in hist if h[0] > now - a.still_s]
            mv = float(np.max(np.ptp(np.array([h[1] for h in hist]), axis=0))) if len(hist) > 5 else 9.9
            if now - last_log > 1.0:
                print(f'    {el:5.1f}s  finger {f:.4f}{" (잡음)" if closed else ""}  움직임 {math.degrees(mv):.1f}°  '
                      f'시작에서 {math.degrees(e_start):.0f}°' + (f'  끝 자세까지 {math.degrees(e_end):.0f}°' if e_end is not None else ''))
                last_log = now
            if el < a.min_run or not closed_since or now - closed_since < a.grip_hold:
                continue
            if e_end is not None and e_end < math.radians(a.end_tol_deg):
                msg, ok = f'잡고 끝 자세 근처 ({math.degrees(e_end):.1f}°)', True
                break
            if e_end is None and away and mv < math.radians(a.still_deg):
                msg, ok = f'잡고 들어 올린 뒤 멈춤 (시작에서 {math.degrees(e_start):.0f}°)', True
                break
        else:
            msg = f'policy 꺼짐 (exit {pol.p.returncode})'
    except KeyboardInterrupt:
        msg = 'Ctrl+C 로 중단'
    n.hold_here()
    n.hold_f = max(0.0, n.hold_f - a.squeeze)      # 실측값 그대로면 힘이 빠짐 → 조금 더 닫아서 붙잡기
    if pol.alive() and pol.running:
        pol.press()
        pol.wait_state(False)
    return ok, msg, time.time() - t_start


def wait_ready(n, pol, label):
    t0 = time.time()
    if not pol.ready:
        print(f'  {label} policy 로딩 기다림…')
    while not pol.ready and pol.alive() and time.time() - t0 < a.load_timeout:
        n.spin(0.1)
    if not pol.ready:
        raise RuntimeError(f'{label} policy 로딩 실패 (위 [policy] 출력 확인)')


def pose_tool(name):
    """<name>_<tool> 이 있으면 그것, 없으면 <name>, 둘 다 없으면 (None, None)."""
    for nm in (f'{name}_{a.tool}', name):
        q, g = load_pose(nm)
        if q is not None:
            return nm, q
    return None, None


SITU = {'0': '둘다빔', '1': '오른쪽참', '2': '왼쪽참'}


def log_row(row):
    if not a.log:
        return
    path = os.path.expanduser(a.log)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(['시각', '공구', '체크포인트', '사이클', '고리상황', '자동판정', '끝까지(s)', '놓기까지(s)',
                        '걸기성공', '메모', '판정메시지'])
        w.writerow(row)


def main():
    model = a.model or f'outputs/train/act_hang_{a.tool}/checkpoints/{a.ckpt}/pretrained_model'
    model = os.path.join(WS, os.path.expanduser(model))
    if not os.path.isdir(model):
        sys.exit(f'모델 없음: {model}')
    for f in ('oa_mode.sh', 'oa_lerobot.sh'):
        if not os.path.exists(f'{WS}/{f}'):
            sys.exit(f'{WS}/{f} 없음')
    start_name = f'{a.start}_{a.tool}' if load_pose(f'{a.start}_{a.tool}')[0] is not None else a.start
    start_q, start_g = load_pose(start_name)
    end_q, _ = load_pose(a.end)
    if start_q is None:
        sys.exit(f'자세 없음: {start_name}')
    refs = {start_name: start_q}
    if end_q is not None:
        refs[a.end] = end_q
    close_v = a.close
    print(f'모델 {model}\n시작 {start_name} (그리퍼 {close_v:.3f}), 끝 판정 기준 {list(refs)}')

    prev_arm = lr_arm()
    if prev_arm != 'right':
        if not os.path.exists(f'{WS}/lerobot_profiles/right.yaml'):
            sys.exit('LeRobot 오른팔 프로필 없음 → oa_lr right 후 oa_lr set right wrist <오른손목캠>')
        print(f'LeRobot 설정 {prev_arm} → right')
        sh(f'bash "{WS}/oa_lerobot.sh" right >/dev/null')
    if not a.take:                                      # 걸기만: 처음부터 걸기 프로필 (right.yaml 은 take 용 top=ABKO 라 없으면 policy 가 못 뜸)
        use_profile(a.hang_profile)

    rclpy.init()
    n = Demo()
    sf = pol = None
    results = []
    try:
        if a.wait_file:                                 # 팔은 다른 스크립트가 움직이는 중: policy 만 먼저 로딩하고 신호 대기
            pol = make_policy(model, a.hang_profile)
            print(f'  걸기 policy 미리 로딩, 시작 신호 기다림 ({a.wait_file})', flush=True)
            while not os.path.exists(a.wait_file):
                if a.wait_pid and not os.path.exists(f'/proc/{a.wait_pid}'):
                    raise RuntimeError('take_to_hang 이 끝나서 걸기 안 함')
                if not pol.alive():
                    raise RuntimeError('걸기 policy 가 꺼짐 (위 [policy] 출력 확인)')
                n.spin(0.1)
            if open(a.wait_file).read().strip() == 'abort':
                raise RuntimeError('take_to_hang 에서 공구를 못 잡아 걸기 안 함')
            print('  시작 신호 받음 → 걸기', flush=True)
        n.hold_here()                                   # 필터가 뜨자마자 지금 자세를 받게
        sf = subprocess.Popen(['bash', '-c', f'source "{WS}/install/setup.bash" && exec {a.sf_cmd}'],
                              cwd=WS, start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        if pol is None:
            pol = None if a.take else make_policy(model, a.hang_profile)    # 로딩은 뒤에서 (사이클 내내 재사용)
        time.sleep(2.0)
        n.ensure('left', 'jtc')
        n.hold_here()
        if a.holding:                                   # JTC 그리퍼 → forward 로 넘어갈 때 쥔 힘 유지
            n.hold_f = max(0.0, n.hold_f - a.squeeze)
            print(f'  공구 쥔 채 시작: 그리퍼 {n.hold_f:.4f} 로 붙잡음')
        n.ensure('right', 'fwd')
        if a.take:                                      # take 모드는 단계마다 policy 를 바꿔 띄움 (카메라는 한 프로세스만)
            take_cycles(n, model, start_name, start_q, refs, results)
        n_cyc = 1 if a.holding else a.cycles
        for c in range(1, n_cyc + 1 if not a.take else 1):
            print(f'\n=== 사이클 {c}/{n_cyc} ===')
            if a.holding:
                n.move(start_q, n.hold_f, f'{start_name} (쥔 채 맞추기)')
                situ = SITU.get('0')
                stage('hang', 0.7)
            else:
                n.grip(a.open, '열기')
                n.move(start_q, a.open, start_name)
                situ = input('  고리 상황? 0=둘다빔 1=오른쪽참 2=왼쪽참 (Enter=0): ').strip() or '0'
                situ = SITU.get(situ, situ)
                input(f'  {a.tool} 를 그리퍼 사이에 넣고 Enter → 닫기 ')
                n.grip(close_v, '닫기')
                ask('  잘 쥐었으면 Enter → policy 실행 (실행 중 Ctrl+C = 이번 사이클 중단) ')
            t0 = time.time()
            if not pol.ready:
                print('  policy 로딩 기다림…')
            while not pol.ready and pol.alive() and time.time() - t0 < a.load_timeout:
                n.spin(0.1)
            if not pol.ready:
                raise RuntimeError('policy 로딩 실패 (위 [policy] 출력 확인)')
            ok, msg, dur = run_once(n, pol, refs)
            print(f'  ■ 자동 판정 {"끝남" if ok else "실패"}: {msg} ({dur:.1f}s)')
            good = ask('  걸기 성공? (y/n, Enter=y): ', 'y' if ok else 'n').strip().lower() in ('', 'y', 'ㅛ')
            note = ask('  메모 (Enter=없음): ', 'take_to_hang' if a.holding else 'auto').strip()
            rel = getattr(n, 'last_release', None)
            log_row([datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'), a.tool, a.ckpt, c, situ,
                     'O' if ok else 'X', f'{dur:.1f}', f'{rel:.1f}' if rel is not None else '', 'O' if good else 'X',
                     note, msg])
            results.append((good, dur))
        if a.holding and results and not results[-1][0]:
            print('  걸기 실패 → 공구 쥔 채 지금 자리에서 멈춤 (그리퍼 안 엶)')
        elif end_q is not None:
            n.grip(a.open, '열기')
            n.move(end_q, a.open, f'{a.end} 정리')
    except KeyboardInterrupt:
        print('\n중단 → 지금 자리 붙잡음')
        n.hold_here()
        results.append((False, 0.0))
    except RuntimeError as e:
        print(f'\n에러: {e}')
        n.hold_here()
        results.append((False, 0.0))
    finally:
        for pp in (pol, getattr(n, 'cur_pol', None)):
            if pp:
                pp.quit()
        finish(n, sf, prev_arm, results)
    if a.auto:
        ok = bool(results) and all(r[0] for r in results)
        stage('done' if ok else 'failed', 1.0 if ok else -1.0)
        sys.exit(0 if ok else 1)


def finish(n, sf, prev_arm, results):
    if True:
        if not a.keep_fwd:
            try:
                n.ensure('right', 'jtc')      # 필터 끄기 전에 JTC 로 잠금
            except Exception as e:  # noqa: BLE001
                print(f'  오른팔 JTC 전환 실패: {e}')
        n.hold_on = False
        kill(sf)
        if prev_arm and prev_arm != 'right' and not a.keep_profile:
            print(f'LeRobot 설정 → {prev_arm} 로 되돌림')
            sh(f'bash "{WS}/oa_lerobot.sh" {prev_arm} >/dev/null', check=False)
        n.destroy_node()
        rclpy.try_shutdown()
    if results:
        if a.log:
            print(f'\n기록: {os.path.expanduser(a.log)}')
        print('결과 (걸기 성공): ' + ', '.join(f'{i + 1} {"O" if r[0] else "X"} ({r[1]:.0f}s)' for i, r in enumerate(results)))


def stage(name, p):
    print(f'@@stage {name} {p:.2f}', flush=True)


def ask(msg, default=''):
    if a.auto:
        return default
    return input(msg)


def use_profile(name):
    """policy 를 띄우기 전에 그 단계 카메라 프로필로 (take=ABKO top, hang=HCAM top). 카메라는 한 프로세스만 열 수 있어 단계마다 바꿈"""
    if name and os.path.exists(f'{WS}/lerobot_profiles/{name}.yaml'):
        sh(f'bash "{WS}/oa_lerobot.sh" use {name} >/dev/null', check=False)
        print(f'  LeRobot 프로필 → {name}')
    elif name:
        print(f'  LeRobot 프로필 {name} 없음 → 지금 설정 그대로')


def take_cycles(n, hang_model, start_name, start_q, refs, results):
    take_model = a.take_model or f'outputs/train/act_take_{a.tool}/checkpoints/{a.take_ckpt}/pretrained_model'
    take_model = os.path.join(WS, os.path.expanduser(take_model))
    if not os.path.isdir(take_model):
        raise RuntimeError(f'take 모델 없음: {take_model}')
    ts_name, ts_q = pose_tool(a.take_start)
    if ts_q is None:
        ts_name, ts_q = a.end, load_pose(a.end)[0]
    if ts_q is None:
        raise RuntimeError(f'take 시작 자세 없음 ({a.take_start} / {a.end})')
    te_name, te_q = pose_tool(a.take_end)
    via_name, via_q = pose_tool(a.via)
    print(f'take 모델 {take_model}\ntake 시작 {ts_name}, 끝 판정 {te_name or "잡고 멈춤"}, 경유 {via_name or "없음"} → {start_name}')
    use_profile(a.take_profile)
    n.cur_pol = make_policy(take_model, a.take_profile)
    for c in range(1, a.cycles + 1):
        print(f'\n=== 사이클 {c}/{a.cycles} (take → hang) ===')
        n.grip(a.open, '열기')
        n.move(ts_q, a.open, ts_name)
        situ = ask('  고리 상황? 0=둘다빔 1=오른쪽참 2=왼쪽참 (Enter=0): ').strip() or '0'
        situ = SITU.get(situ, situ)
        ask(f'  AMR 칸에 {a.tool} 놓고 Enter → take 실행 (실행 중 Ctrl+C = 중단) ')
        if n.cur_pol is None:
            use_profile(a.take_profile)
            n.cur_pol = make_policy(take_model, a.take_profile)
        wait_ready(n, n.cur_pol, 'take')
        stage('take', 0.2)
        tok, tmsg, tdur = run_take(n, n.cur_pol, ts_q, te_q)
        print(f'  ■ take {"OK" if tok else "실패"}: {tmsg} ({tdur:.1f}s)')
        n.cur_pol.quit()
        n.cur_pol = None
        hok, hmsg, hdur, rel = False, 'take 실패로 안 함', 0.0, None
        if tok or ask('  take 실패. 그래도 걸기 할까? (y/N): ', 'n').strip().lower() == 'y':
            stage('to_hang_start', 0.5)
            use_profile(a.hang_profile)
            n.cur_pol = make_policy(hang_model, a.hang_profile)              # 옮기는 동안 로딩
            f_hold = n.hold_f
            if via_q is not None:
                n.move(via_q, f_hold, via_name)
            n.move(start_q, f_hold, start_name)
            wait_ready(n, n.cur_pol, 'hang')
            stage('hang', 0.7)
            hok, hmsg, hdur = run_once(n, n.cur_pol, refs)
            rel = getattr(n, 'last_release', None)
            print(f'  ■ hang {"끝남" if hok else "실패"}: {hmsg} ({hdur:.1f}s)')
            n.cur_pol.quit()
            n.cur_pol = None
        good = ask('  전체 성공? (y/n, Enter=y): ', 'y' if (tok and hok) else 'n').strip().lower() in ('', 'y', 'ㅛ')
        note = ask('  메모 (Enter=없음): ', 'auto').strip()
        log_row([datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'), a.tool, f'take:{a.take_ckpt}/hang:{a.ckpt}', c, situ,
                 'O' if (tok and hok) else 'X', f'{tdur + hdur:.1f}', f'{rel:.1f}' if rel is not None else '',
                 'O' if good else 'X', note, f'take: {tmsg} ({tdur:.1f}s) / hang: {hmsg} ({hdur:.1f}s)'])
        results.append((good, tdur + hdur))
        if c < a.cycles:
            use_profile(a.take_profile)
            n.cur_pol = make_policy(take_model, a.take_profile)              # 다음 사이클 take 미리 로딩


if __name__ == '__main__':
    main()
