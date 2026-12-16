#!/usr/bin/env python3
"""OpenArm 도구 전달 시나리오 오케스트레이터 (단계별 Enter 확인).

  1. 왼팔: ACT 로 도구 집기                         (left forward + safety_filter)
  2. 왼팔: left_handover 자세로                     (left JTC)
  3. 오른팔: bringup 자세 -> right_receive (서빙판 받기)  (right JTC, 왼팔 도착 후 순차)
  4. 왼팔: 그리퍼 크게 열기 -> 팔 빼기 (left_release_exit 또는 --exit-joint)
  5. 오른팔: right_cart_above 로 (cartesian_move.py: 서빙판 수평 유지, 들기 -> 수평 이동 -> 내리기)
  6. 왼팔: left_start 로 복귀 (오른팔이 비킨 뒤라 부딪히지 않음)
  7. 오른팔: right_decline(저장한 붓기 자세)으로 기울여 붓기 -> 잠시 유지 -> 원위치, 토크 차이 출력
     (right_decline 이 없으면 --tilt-joint / --tilt-deg 로 관절 하나만 기울임)
  8. 오른팔: 시작 자세(또는 right_standby)로 복귀, 왼팔은 forward 로 되돌려 다음 집기 준비

전제
  - 가상환경은 끄고 실행 (deactivate). policy 만 --venv(.venv_lerobot) 안에서 따로 실행된다
  - bringup: robot_controller:=forward_position_controller  (각 팔의 JTC 는 스크립트가 load/전환)
  - safety_filter 실행 중 (1단계 ACT 용)
  - 5단계: moveit.launch.py (servo 없이) 실행 중, cartesian.py(또는 cartesian_move.py)가 같은 폴더에
  - 저장 자세 (~/openarm_poses.yaml, save_pose.py 로 저장):
      left_start, left_handover, right_receive, right_cart_above
      (선택) right_standby, left_release_exit, right_decline
사용
  python3 orchestrator.py --tool hammer
  python3 orchestrator.py --tool power_drill --auto-stop --vel 0.25
  python3 orchestrator.py --skip-pick                 # 1단계 생략 (손에 도구를 쥐여 놓고 시험)
  python3 orchestrator.py --from 6                    # 6단계부터 (부분 시험)
  python3 orchestrator.py --tool hammer --until 4     # 전달까지만 (right_cart_above 없어도 됨)
기록: ~/openarm_task_log.csv  (task_id, request_time, tool_id, status, start_time, end_time)

주의: 이동은 관절 공간 직선 보간(충돌 검사 없음). 처음엔 --vel 0.15 로 천천히.
"""
import argparse, csv, os, select, subprocess, sys, time
from datetime import datetime
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory, GripperCommand
from controller_manager_msgs.srv import (ListControllers, LoadController,
                                         ConfigureController, SwitchController)

WS = os.path.expanduser('~/dev_ws/edu_openarm')
LOG = os.path.expanduser('~/openarm_task_log.csv')


SYS_PY = '/usr/bin/python3'      # MoveIt·ROS 노드는 시스템 파이썬으로


def no_venv_env():
    """가상환경을 뺀 환경 변수 (Cartesian 은 시스템 파이썬 + ROS 로)."""
    env = os.environ.copy()
    v = env.pop('VIRTUAL_ENV', None)
    if v:
        env['PATH'] = os.pathsep.join(p for p in env.get('PATH', '').split(os.pathsep)
                                      if not p.startswith(v))
    env.pop('PYTHONHOME', None)
    return env


def dur(t):
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


def joints(arm):
    return [f'openarm_{arm}_joint{i}' for i in range(1, 8)]


def fwd(arm):
    return f'{arm}_forward_position_controller'


def jtc(arm):
    return f'{arm}_joint_trajectory_controller'


class Abort(Exception):
    pass


# ======================================================================
class Robot(Node):
    def __init__(self, a):
        super().__init__('openarm_orchestrator')
        self.a = a
        self.state, self.effort = {}, {}
        self.create_subscription(JointState, '/joint_states', self._cb, 10)
        cm = '/controller_manager'
        self.c_list = self.create_client(ListControllers, f'{cm}/list_controllers')
        self.c_load = self.create_client(LoadController, f'{cm}/load_controller')
        self.c_conf = self.create_client(ConfigureController, f'{cm}/configure_controller')
        self.c_sw = self.create_client(SwitchController, f'{cm}/switch_controller')
        self.traj = {arm: ActionClient(self, FollowJointTrajectory,
                                       f'/{jtc(arm)}/follow_joint_trajectory')
                     for arm in ('left', 'right')}
        self.grip = {arm: ActionClient(self, GripperCommand,
                                       f'/{arm}_gripper_controller/gripper_cmd')
                     for arm in ('left', 'right')}

    def _cb(self, m):
        for i, n in enumerate(m.name):
            self.state[n] = m.position[i]
            if len(m.effort) > i:
                self.effort[n] = m.effort[i]

    def spin_for(self, t):
        end = time.time() + t
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=5.0):
            raise Abort(f'{client.srv_name} 서비스 없음 (bringup 확인)')
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if fut.result() is None:
            raise Abort(f'{client.srv_name} 응답 없음')
        return fut.result()

    # ---------------- 컨트롤러 ----------------
    def controllers(self):
        return {c.name: c.state for c in self.call(self.c_list, ListControllers.Request()).controller}

    def _ensure_loaded(self, name):
        st = self.controllers().get(name)
        if st is None:
            if not self.call(self.c_load, LoadController.Request(name=name)).ok:
                raise Abort(f'{name} load 실패 (컨트롤러 yaml 에 정의돼 있는지 확인)')
            st = 'unconfigured'
        if st == 'unconfigured':
            if not self.call(self.c_conf, ConfigureController.Request(name=name)).ok:
                raise Abort(f'{name} configure 실패')

    def use(self, arm, mode):
        """mode: 'jtc' | 'fwd'. 이미 그 모드면 아무것도 안 함."""
        on, off = (jtc(arm), fwd(arm)) if mode == 'jtc' else (fwd(arm), jtc(arm))
        st = self.controllers()
        if st.get(on) == 'active':
            return
        self._ensure_loaded(on)
        req = SwitchController.Request()
        req.activate_controllers = [on]
        req.deactivate_controllers = [off] if st.get(off) == 'active' else []
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True
        req.timeout = dur(5.0)
        ok = self.call(self.c_sw, req).ok and self.controllers().get(on) == 'active'
        print(f'    컨트롤러 {arm}: {off} -> {on} {"OK" if ok else "실패"}')
        if not ok:
            raise Abort(f'{arm} 컨트롤러 전환 실패')

    # ---------------- 상태 ----------------
    def q(self, arm):
        self.spin_for(0.2)
        js = joints(arm)
        if any(j not in self.state for j in js):
            raise Abort(f'/joint_states 에 {arm} 관절 없음')
        return np.array([self.state[j] for j in js])

    def mean_effort(self, name, t=0.5):
        vals, end = [], time.time() + t
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if name in self.effort:
                vals.append(self.effort[name])
        return float(np.mean(vals)) if vals else float('nan')

    # ---------------- 이동 (JTC) ----------------
    def move(self, arm, goal, label, vel=None):
        self.move_many([(arm, goal, label, vel)])

    def move_many(self, items):
        """여러 팔을 동시에 JTC 로 이동. items = [(arm, goal, label, vel), ...]"""
        sent = []
        for arm, goal, label, vel in items:
            vel = vel or self.a.vel
            self.use(arm, 'jtc')
            cli = self.traj[arm]
            if not cli.wait_for_server(timeout_sec=5.0):
                raise Abort(f'/{jtc(arm)}/follow_joint_trajectory 없음')
            cur = self.q(arm)
            diff = goal - cur
            T = max(float(np.max(np.abs(diff))) / vel, 1.0)
            print(f'    {arm} -> {label}: 최대 {np.degrees(np.max(np.abs(diff))):.1f}°, {T:.1f}s')
            jt = JointTrajectory(joint_names=joints(arm))
            for t in np.arange(0.05, T + 1e-9, 0.05):
                s_ = t / T
                s_ = 3 * s_**2 - 2 * s_**3
                jt.points.append(JointTrajectoryPoint(positions=(cur + diff * s_).tolist(),
                                                      time_from_start=dur(float(t))))
            jt.points[-1].velocities = [0.0] * 7
            sent.append((arm, goal, label, T, cli.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt))))
        results = []
        for arm, goal, label, T, fut in sent:
            rclpy.spin_until_future_complete(self, fut)
            h = fut.result()
            if h is None or not h.accepted:
                raise Abort(f'{arm} 궤적 거부됨 (관절 한계/컨트롤러 확인)')
            results.append((arm, goal, label, T, h.get_result_async()))
        for arm, goal, label, T, res in results:
            rclpy.spin_until_future_complete(self, res, timeout_sec=T + 10)
        self.spin_for(self.a.settle)
        for arm, goal, label, T, _ in results:
            e = np.degrees(goal - self.q(arm))
            err = float(np.max(np.abs(e)))
            print(f'    {arm} 도착, 오차 최대 {err:.2f}° (J{int(np.argmax(np.abs(e))) + 1})  '
                  + ' '.join(f'J{i + 1}={v:+.1f}' for i, v in enumerate(e)))
            if err > self.a.max_err:
                raise Abort(f'{label} 도착 오차 {err:.1f}° > {self.a.max_err}°')

    # ---------------- 그리퍼 ----------------
    def gripper(self, arm, target, dt=None, fast=False):
        dt = dt or self.a.grip_dt
        cli = self.grip[arm]
        if not cli.wait_for_server(timeout_sec=3.0):
            raise Abort(f'/{arm}_gripper_controller/gripper_cmd 없음')
        self.spin_for(0.2)
        cur = self.state.get(f'openarm_{arm}_finger_joint1', target)
        steps = 1 if fast else max(1, int(abs(target - cur) / 0.003))
        for p in np.linspace(cur, target, steps + 1)[1:]:
            g = GripperCommand.Goal()
            g.command.position = float(p)
            g.command.max_effort = 10.0
            cli.send_goal_async(g)
            self.spin_for(dt)
        self.spin_for(0.3)
        print(f'    {arm} 그리퍼 {cur:.3f} -> {target:.3f}')

    # ---------------- 1. ACT 집기 ----------------
    def pick(self, tool):
        model = f'outputs/train/act_pick_{tool}/checkpoints/{self.a.ckpt}/pretrained_model'
        if not os.path.isdir(os.path.join(WS, model)):
            raise Abort(f'모델 없음: {WS}/{model}')
        if self.controllers().get(fwd('left')) != 'active':
            self.use('left', 'fwd')
            print('    ※ 왼팔을 forward 로 전환했습니다. safety_filter 를 재시작한 뒤 Enter')
            input()
        print(f'    policy: {model}')
        print('    policy 준비되면 Enter = 시작 / 동작이 끝나 팔이 멈추면 Enter = 정지'
              + (' (--auto-stop: 잡고 멈추면 자동 정지)' if self.a.auto_stop else ''))
        venv = os.path.expanduser(self.a.venv)
        if not os.path.exists(os.path.join(venv, 'bin', 'activate')):
            raise Abort(f'LeRobot 가상환경 없음: {venv} (--venv 로 경로 지정)')
        sh = (f'source "{venv}/bin/activate" && source "{WS}/install/setup.bash" && '
              f'exec ros2 run openarm_lerobot policy "{model}"')
        print(f'    (policy 는 가상환경 {venv} 안에서 실행)')
        p = subprocess.Popen(['bash', '-c', sh], cwd=WS, stdin=subprocess.PIPE, text=True)
        started, t_start, hist = False, None, []
        finger = 'openarm_left_finger_joint1'
        try:
            while p.poll() is None:
                self.spin_for(0.03)
                if select.select([sys.stdin], [], [], 0)[0]:
                    line = sys.stdin.readline()
                    if not started:
                        p.stdin.write(line if line.strip() else '\n'); p.stdin.flush()
                        started, t_start = True, time.time()
                        print('    -> policy 시작')
                        continue
                    print('    수동 정지'); break
                if not (self.a.auto_stop and started) or finger not in self.state:
                    continue
                now = time.time()
                hist.append((now, np.array([self.state[j] for j in joints('left')]),
                             self.state[finger]))
                hist = [h for h in hist if h[0] > now - self.a.still_t]
                if now - t_start < self.a.min_run or len(hist) < 10:
                    continue
                qs = np.array([h[1] for h in hist])
                arm_still = float(np.max(qs.max(0) - qs.min(0))) < self.a.still_rad
                f = hist[-1][2]
                if arm_still and self.a.closed_min < f < self.a.closed_max:
                    print(f'    잡은 채 {self.a.still_t}s 정지 감지 (finger={f:.4f}) -> 자동 정지')
                    break
        finally:
            if p.poll() is None:
                try:
                    p.stdin.write('q\n'); p.stdin.flush(); p.wait(timeout=10)
                except Exception:
                    p.terminate(); p.wait(timeout=5)
        f = self.state.get(finger, float('nan'))
        print(f'    policy 정지, finger={f:.4f}')
        if self.a.check_grasp and not (self.a.closed_min < f < self.a.closed_max):
            raise Abort(f'잡기 실패로 판단 (finger={f:.4f}, 범위 {self.a.closed_min}~{self.a.closed_max})')


# ======================================================================
def load_poses(path, need_cart=True):
    data = yaml.safe_load(open(os.path.expanduser(path))) or {}
    out = {}
    for name, need in [('left_start', 'left'), ('left_handover', 'left'),
                       ('right_standby', 'right'), ('right_receive', 'right'),
                       ('right_cart_above', 'right'), ('left_release_exit', 'left'),
                       ('right_decline', 'right')]:
        p = data.get(name)
        if p is None and (name in ('right_standby', 'left_release_exit', 'right_decline')
                          or (name == 'right_cart_above' and not need_cart)):
            continue                     # 없으면 시작할 때의 오른팔 자세(bringup 자세)로 복귀
        if p is None or p.get('arm') != need:
            sys.exit(f'[ERR] {path} 에 {need} 팔 자세 {name} 없음 '
                     f'(python3 save_pose.py {name} --arm {need})')
        out[name] = np.array(p['positions'][:7], dtype=float)
    return out


def log_task(row):
    new = not os.path.exists(LOG)
    with open(LOG, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['task_id', 'request_time', 'tool_id', 'status',
                                          'start_time', 'end_time'])
        if new:
            w.writeheader()
        w.writerow(row)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tool', default='hammer')
    ap.add_argument('--ckpt', default='last')
    ap.add_argument('--venv', default='~/dev_ws/edu_openarm/.venv_lerobot',
                    help='policy(LeRobot)를 돌릴 가상환경 경로')
    ap.add_argument('--file', default='~/openarm_poses.yaml')
    ap.add_argument('--vel', type=float, default=0.4, help='최대 관절 속도 rad/s')
    ap.add_argument('--sequential', action='store_true',
                    help='동시 동작 끄기 (2·3단계, 5·6단계를 하나씩)')
    ap.add_argument('--cart-speed', type=float, default=0.2,
                    help='5단계 Cartesian 속도 (MoveIt velocity scaling, 0~1)')
    ap.add_argument('--left-trigger', type=float, default=0.1,
                    help='오른팔 관절이 이만큼(rad) 움직이면 왼팔 복귀 시작')
    ap.add_argument('--left-delay', type=float, default=1.0, help='그 뒤 왼팔 출발까지 대기 s')
    ap.add_argument('--tray-vel', type=float, default=0.15, help='--joint-cart 일 때 오른팔 속도')
    ap.add_argument('--cart-script', default='cartesian.py',
                    help='5단계 Cartesian 스크립트 파일 이름 (같은 폴더, 없으면 cartesian_move.py 도 찾음)')
    ap.add_argument('--lift', type=float, default=0.05, help='Cartesian 이동 때 먼저 들어 올릴 높이 m')
    ap.add_argument('--yaw-dir', choices=['short', '+', '-'], default='short',
                    help='5단계 서빙판 수직축 회전 방향 (180° 근처면 + 또는 - 로 바깥쪽 지정)')
    ap.add_argument('--joint-cart', action='store_true',
                    help='5단계를 Cartesian 대신 관절 보간으로 (판이 중간에 기울 수 있음)')
    ap.add_argument('--tilt-joint', type=int, default=7, help='붓기에 쓸 오른팔 관절 번호')
    ap.add_argument('--tilt-deg', type=float, default=45.0, help='기울일 각도 (부호로 방향)')
    ap.add_argument('--pour-vel', type=float, default=0.3, help='기울일 때 관절 속도 rad/s')
    ap.add_argument('--tilt-hold', type=float, default=1.5, help='기울인 채 유지 시간 s')
    ap.add_argument('--open', type=float, default=0.04, help='왼팔 그리퍼 놓을 때 값 (크게)')
    ap.add_argument('--open-slow', action='store_true', help='그리퍼를 단계로 나눠 천천히 열기')
    ap.add_argument('--release-wait', type=float, default=0.5, help='연 뒤 물체가 떨어질 시간 s')
    ap.add_argument('--exit-joint', type=int, default=0, help='left_release_exit 없을 때 뺄 관절 번호')
    ap.add_argument('--exit-deg', type=float, default=-10.0, help='그 관절을 움직일 각도 (부호로 방향)')
    ap.add_argument('--exit-vel', type=float, default=0.3, help='빼는 속도 rad/s')
    ap.add_argument('--grip-dt', type=float, default=0.15)
    ap.add_argument('--max-err', type=float, default=8.0, help='도착 오차 허용 deg, 넘으면 중단')
    ap.add_argument('--settle', type=float, default=0.3, help='도착 후 오차를 재기 전 대기 s')
    ap.add_argument('--auto-stop', action='store_true', help='잡은 채 팔이 멈추면 policy 자동 정지')
    ap.add_argument('--still-t', type=float, default=1.5)
    ap.add_argument('--still-rad', type=float, default=0.01)
    ap.add_argument('--min-run', type=float, default=4.0, help='시작 후 이 시간 전에는 자동 정지 안 함')
    ap.add_argument('--closed-min', type=float, default=0.002)
    ap.add_argument('--closed-max', type=float, default=0.015)
    ap.add_argument('--check-grasp', action='store_true', help='정지 시 그리퍼 값으로 잡기 성공 확인')
    ap.add_argument('--skip-pick', action='store_true')
    ap.add_argument('--from', dest='start_step', type=int, default=1)
    ap.add_argument('--until', type=int, default=8, help='이 단계까지만 실행 (예: 5 = 전달까지)')
    ap.add_argument('--yes', action='store_true', help='2단계 이후 Enter 확인 생략')
    a = ap.parse_args()

    if os.environ.get('VIRTUAL_ENV'):
        print(f"[주의] 가상환경({os.environ['VIRTUAL_ENV']}) 안에서 실행 중 — orchestrator 는 deactivate 후 실행하세요. "
              "policy 는 스크립트가 알아서 가상환경으로 실행합니다.")
    P = load_poses(a.file, need_cart=a.until >= 5)
    rclpy.init()
    r = Robot(a)
    r.spin_for(0.5)

    task = {'task_id': datetime.now().strftime('%Y%m%d%H%M%S'),
            'request_time': datetime.now().isoformat(timespec='seconds'),
            'tool_id': a.tool, 'status': 'pending', 'start_time': '', 'end_time': ''}

    def step(n, title, fn):
        if n < a.start_step or n > a.until:
            return
        print(f'\n[{n}] {title}')
        if n >= 2 and not a.yes:
            input('    Enter = 실행 (Ctrl+C = 중단) ')
        fn()

    tj = joints('right')[a.tilt_joint - 1]
    try:
        print('컨트롤러:', {k: v for k, v in r.controllers().items() if 'gripper' not in k})
        r.use('right', 'jtc')                      # 오른팔은 처음부터 자세 유지 모드
        right_home = P.get('right_standby')
        home_name = 'right_standby'
        if right_home is None:
            right_home, home_name = r.q('right'), '시작 자세(bringup)'
            print('    right_standby 없음 -> 끝나면 지금 오른팔 자세로 복귀')
        task['start_time'] = datetime.now().isoformat(timespec='seconds')

        task['status'] = 'picking'
        if not a.skip_pick:
            step(1, f'왼팔 ACT 집기 ({a.tool})', lambda: r.pick(a.tool))

        task['status'] = 'handover'
        if a.sequential or a.start_step > 2 or a.until < 3:
            step(2, '왼팔 -> left_handover', lambda: r.move('left', P['left_handover'], 'left_handover'))
            step(3, '오른팔 -> right_receive', lambda: r.move('right', P['right_receive'], 'right_receive'))
        else:
            step(2, '왼팔 left_handover + 오른팔 right_receive (동시)', lambda: r.move_many([
                ('left', P['left_handover'], 'left_handover', None),
                ('right', P['right_receive'], 'right_receive', None)]))
            print('\n[3] (2단계와 함께 완료)')
        def release():
            r.gripper('left', a.open, fast=not a.open_slow)
            r.spin_for(a.release_wait)
            if 'left_release_exit' in P:                     # 저장한 빼기 자세로
                r.move('left', P['left_release_exit'], 'left_release_exit', vel=a.exit_vel)
            elif a.exit_joint:                               # 관절 하나만 살짝
                q = r.q('left'); q[a.exit_joint - 1] += np.radians(a.exit_deg)
                r.move('left', q, f'빼기 J{a.exit_joint} {a.exit_deg:+.0f}°', vel=a.exit_vel)
            else:
                print('    (빼기 자세 없음: left_release_exit 저장 또는 --exit-joint 지정)')
        step(4, '왼팔 그리퍼 크게 열기 -> 팔 빼기', release)
        task['status'] = 'pouring'

        left_done = [False]

        def to_cart():
            """서빙판 수평 유지: cartesian_move.py (MoveIt Cartesian path, 손끝 방향 고정)."""
            if a.joint_cart:
                r.move('right', P['right_cart_above'], 'right_cart_above (관절 보간)', vel=a.tray_vel)
                return
            here = os.path.dirname(os.path.abspath(__file__))
            cands = [a.cart_script, 'cartesian.py', 'cartesian_move.py']
            script = next((os.path.join(here, c) for c in cands if os.path.exists(os.path.join(here, c))),
                          os.path.join(here, a.cart_script))
            cmd = [SYS_PY, script, '--arm', 'right', '--start', 'right_receive',
                   '--goal', 'right_cart_above', '--lift', str(a.lift), '--file', a.file,
                   '--yaw-dir', a.yaw_dir, '--yes']
            if not os.path.exists(script):
                raise Abort(f'Cartesian 스크립트 없음: {", ".join(cands)} 중 하나를 orchestrator.py 와 같은 폴더에')
            cmd += ['--speed', str(a.cart_speed)]
            print('    ' + ' '.join(cmd[1:]))
            overlap = (not a.sequential) and a.until >= 6
            q0 = r.q('right')
            proc = subprocess.Popen(cmd, env=no_venv_env())
            if overlap:                                      # 오른팔이 움직이기 시작하면 왼팔도 복귀
                while proc.poll() is None:
                    r.spin_for(0.05)
                    if np.max(np.abs(r.q('right') - q0)) > a.left_trigger:
                        break
                if proc.poll() is None or proc.returncode == 0:
                    r.spin_for(a.left_delay)
                    print('    (오른팔이 비키는 중 -> 왼팔 left_start 복귀 동시 진행)')
                    r.move('left', P['left_start'], 'left_start')
                    left_done[0] = True
            rc = proc.wait()
            r.spin_for(a.settle)
            e = np.degrees(r.q('right') - P['right_cart_above'])
            print('    도착 관절값 - 저장값[deg]: ' + ' '.join(f'J{i + 1}={v:+.1f}' for i, v in enumerate(e)))
            if rc != 0:
                raise Abort(f'Cartesian 이동 실패 (exit {rc}) — 계획 달성률, move_group 실행 여부 확인')
            if np.max(np.abs(e)) > a.max_err:
                print('    ※ 손끝 위치·방향은 맞지만 팔 모양(관절 구성)이 저장값과 다릅니다 (7자유도 여유도).'
                      ' 7단계는 지금 관절값 기준으로 기울입니다.')
        step(5, '오른팔 -> right_cart_above (서빙판 수평 유지, Cartesian path)', to_cart)
        if left_done[0]:
            print('\n[6] (5단계와 함께 완료)')
        else:
            step(6, '왼팔 -> left_start (복귀)', lambda: r.move('left', P['left_start'], 'left_start'))

        def pour():
            base = r.q('right')
            if 'right_decline' in P:                         # 저장한 붓기 자세와 카트 위 자세의 차이만큼
                d = P['right_decline'] - P['right_cart_above']
                tilted = base + d                             # 지금 관절 구성 기준으로 같은 만큼 기울임
                jt_i = int(np.argmax(np.abs(d)))
                label = f'right_decline 만큼 (J{jt_i + 1} {np.degrees(d[jt_i]):+.0f}°, 지금 자세 기준)'
            else:                                            # 관절 하나만 --tilt-deg
                jt_i = a.tilt_joint - 1
                tilted = base.copy(); tilted[jt_i] += np.radians(a.tilt_deg)
                label = f'J{jt_i + 1} {a.tilt_deg:+.0f}° 기울이기'
            tjn = joints('right')[jt_i]
            e0 = r.mean_effort(tjn)
            r.move('right', tilted, label, vel=a.pour_vel)
            r.spin_for(a.tilt_hold)
            r.move('right', base, '원위치 (카트 위)', vel=a.vel)
            r.spin_for(0.5)
            e1 = r.mean_effort(tjn)
            print(f'    {tjn} 토크 붓기 전 {e0:+.3f} / 후 {e1:+.3f} Nm, 차이 {e1 - e0:+.3f} Nm'
                  ' (같은 자세 비교, 임계값은 실측 후 결정)')
        step(7, '붓기 (right_decline 또는 --tilt-joint)', pour)

        def finish():
            r.move('right', right_home, home_name)
            r.use('left', 'fwd')
            print('    왼팔 forward 복귀 -> 다음 집기 전에 safety_filter 재시작')
        step(8, '오른팔 -> 대기(시작) 자세, 왼팔 forward 복귀', finish)
        task['status'] = 'done' if a.until >= 8 else 'handover'
        print('\n완료' if a.until >= 8 else f'\n{a.until}단계까지 완료 (--until)')
    except (Abort, KeyboardInterrupt) as e:
        task['status'] = 'cancelled' if isinstance(e, KeyboardInterrupt) else 'failed'
        print(f'\n[중단] {e if str(e) else "사용자 취소"}  — 팔은 마지막 명령 위치에서 정지')
    finally:
        task['end_time'] = datetime.now().isoformat(timespec='seconds')
        log_task(task)
        print(f'기록: {LOG}  status={task["status"]}')
        r.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
