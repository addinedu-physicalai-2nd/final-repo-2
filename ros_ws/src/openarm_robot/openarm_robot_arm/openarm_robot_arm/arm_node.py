"""③ 기술층: 팔 기술 (ArmMove action 서버 ~/move). orchestrator.py 의 Robot 클래스 이식.

skill: joint / both / cartesian / tilt / offset / grip / mode  (openarm_robot_interfaces/action/ArmMove.action)

- 관절 이동은 JTC(follow_joint_trajectory)에 smoothstep 궤적을 직접 보냄 (충돌 검사 없음)
- cartesian 은 MoveIt 이 필요해서 tools 의 cartesian.py 를 시스템 파이썬으로 실행 (12-15 실물 검증한 그 코드)
- 그리퍼는 별도 GripperActionController
- 저장 자세는 poses_file (save_pose.py 가 쓰는 ~/openarm_poses.yaml). 매 goal 마다 다시 읽음 (자세를 고친 뒤 노드 재시작 불필요)
- 취소: 보낸 JTC goal 취소 / cartesian 프로세스 종료. 팔은 그 자리에서 멈춤
"""
import os
import subprocess
import threading
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from controller_manager_msgs.srv import (ConfigureController, ListControllers, LoadController,
                                         SwitchController)
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_robot_interfaces.action import ArmMove

SYS_PY = '/usr/bin/python3'
ARMS = ('left', 'right')


class Fail(Exception):
    pass


class Canceled(Exception):
    pass


def dur(t):
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


def joints(arm):
    return [f'openarm_{arm}_joint{i}' for i in range(1, 8)]


def fwd(arm):
    return f'{arm}_forward_position_controller'


def jtc(arm):
    return f'{arm}_joint_trajectory_controller'


def no_venv_env():
    env = os.environ.copy()
    v = env.pop('VIRTUAL_ENV', None)
    if v:
        env['PATH'] = os.pathsep.join(p for p in env.get('PATH', '').split(os.pathsep) if not p.startswith(v))
    env.pop('PYTHONHOME', None)
    return env


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.poses_file = os.path.expanduser(P('poses_file', '~/openarm_poses.yaml'))
        self.vel = P('vel', 0.4)
        self.settle = P('settle_s', 0.3)
        self.max_err = P('max_err_deg', 8.0)
        self.grip_step = P('grip_step', 0.003)
        self.grip_dt = P('grip_dt', 0.15)
        self.min_frac = P('cart_min_frac', 0.97)
        self.cart_script = P('cart_script', '')     # 비우면 openarm_robot_tools/share/scripts/cartesian.py

        self.cb = ReentrantCallbackGroup()
        self.locks = {a: threading.Lock() for a in ARMS}   # 팔마다 하나: 왼팔·오른팔 goal 은 동시에 가능
        self.tl = threading.local()                         # 지금 스레드의 goal (취소 확인용)
        self.active = {}                                    # goal_id → [JTC goal handle | Popen]
        self.state, self.effort = {}, {}
        self.create_subscription(JointState, '/joint_states', self._js, 10, callback_group=self.cb)
        cm = '/controller_manager'
        self.c_list = self.create_client(ListControllers, f'{cm}/list_controllers', callback_group=self.cb)
        self.c_load = self.create_client(LoadController, f'{cm}/load_controller', callback_group=self.cb)
        self.c_conf = self.create_client(ConfigureController, f'{cm}/configure_controller', callback_group=self.cb)
        self.c_sw = self.create_client(SwitchController, f'{cm}/switch_controller', callback_group=self.cb)
        self.traj = {a: ActionClient(self, FollowJointTrajectory, f'/{jtc(a)}/follow_joint_trajectory',
                                     callback_group=self.cb) for a in ARMS}
        self.grip = {a: ActionClient(self, GripperCommand, f'/{a}_gripper_controller/gripper_cmd',
                                     callback_group=self.cb) for a in ARMS}
        self.server = ActionServer(self, ArmMove, '~/move', self.execute, callback_group=self.cb,
                                   goal_callback=self.on_goal, cancel_callback=self.on_cancel)
        self.get_logger().info(f'arm_node 준비 (자세 파일 {self.poses_file})')

    # ------------------------------------------------------------ 공통
    def _js(self, m):
        for i, n in enumerate(m.name):
            self.state[n] = m.position[i]
            if len(m.effort) > i:
                self.effort[n] = m.effort[i]

    @property
    def gh(self):
        return getattr(self.tl, 'gh', None)

    def _act(self):
        return self.active.setdefault(bytes(self.gh.goal_id.uuid), [])

    def wait(self, fut, timeout=10.0, what=''):
        end = time.time() + timeout
        while not fut.done():
            if self.gh is not None and self.gh.is_cancel_requested:
                raise Canceled()
            if time.time() > end:
                raise Fail(f'{what} 응답 없음')
            time.sleep(0.01)
        return fut.result()

    def sleep(self, t):
        end = time.time() + t
        while time.time() < end:
            if self.gh is not None and self.gh.is_cancel_requested:
                raise Canceled()
            time.sleep(0.02)

    def call(self, cli, req, timeout=10.0):
        if not cli.wait_for_service(timeout_sec=5.0):
            raise Fail(f'{cli.srv_name} 없음 (bringup 확인)')
        return self.wait(cli.call_async(req), timeout, cli.srv_name)

    def poses(self):
        try:
            return yaml.safe_load(open(self.poses_file)) or {}
        except FileNotFoundError:
            raise Fail(f'자세 파일 없음: {self.poses_file}')

    def pose(self, name, arm=None):
        p = self.poses().get(name)
        if p is None:
            raise Fail(f'저장 자세 없음: {name} (save_pose.py {name} --arm ...)')
        if arm and p.get('arm') != arm:
            raise Fail(f'{name} 은 {p.get("arm")} 팔 자세 ({arm} 팔로 요청)')
        return p.get('arm'), np.array(p['positions'][:7], float)

    def q(self, arm):
        js = joints(arm)
        if any(j not in self.state for j in js):
            raise Fail(f'/joint_states 에 {arm} 관절 없음')
        return np.array([self.state[j] for j in js])

    # ------------------------------------------------------------ 컨트롤러
    def controllers(self):
        return {c.name: c.state for c in self.call(self.c_list, ListControllers.Request()).controller}

    def use(self, arm, mode):
        on, off = (jtc(arm), fwd(arm)) if mode == 'jtc' else (fwd(arm), jtc(arm))
        st = self.controllers()
        if st.get(on) == 'active':
            return
        if st.get(on) is None:
            if not self.call(self.c_load, LoadController.Request(name=on)).ok:
                raise Fail(f'{on} load 실패')
            st[on] = 'unconfigured'
        if st.get(on) == 'unconfigured' and not self.call(self.c_conf, ConfigureController.Request(name=on)).ok:
            raise Fail(f'{on} configure 실패')
        req = SwitchController.Request(activate_controllers=[on],
                                       deactivate_controllers=[off] if st.get(off) == 'active' else [],
                                       strictness=SwitchController.Request.STRICT, activate_asap=True,
                                       timeout=dur(5.0))
        if not (self.call(self.c_sw, req).ok and self.controllers().get(on) == 'active'):
            raise Fail(f'{arm} 컨트롤러 전환 실패 ({off} → {on})')
        self.get_logger().info(f'{arm}: {off} → {on}')

    # ------------------------------------------------------------ 이동
    def move_many(self, items, fb):
        """items = [(arm, goal(np 7), label, vel)] 동시에 JTC 로."""
        sent = []
        for arm, goal, label, vel in items:
            self.use(arm, 'jtc')
            cli = self.traj[arm]
            if not cli.wait_for_server(timeout_sec=5.0):
                raise Fail(f'/{jtc(arm)}/follow_joint_trajectory 없음')
            cur = self.q(arm)
            diff = goal - cur
            T = max(float(np.max(np.abs(diff))) / (vel or self.vel), 1.0)
            jt = JointTrajectory(joint_names=joints(arm))
            for t in np.arange(0.05, T + 1e-9, 0.05):
                s = t / T
                s = 3 * s ** 2 - 2 * s ** 3
                jt.points.append(JointTrajectoryPoint(positions=(cur + diff * s).tolist(),
                                                      time_from_start=dur(float(t))))
            jt.points[-1].velocities = [0.0] * 7
            self.get_logger().info(f'{arm} → {label}: 최대 {np.degrees(np.max(np.abs(diff))):.1f}°, {T:.1f}s')
            sent.append((arm, goal, label, T, cli.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt))))
        res = []
        for arm, goal, label, T, f in sent:
            h = self.wait(f, 5.0, f'{arm} 궤적')
            if h is None or not h.accepted:
                raise Fail(f'{arm} 궤적 거부 (관절 한계/컨트롤러 확인)')
            self._act().append(h)
            res.append((arm, goal, label, T, h.get_result_async()))
        t0, Tmax = time.time(), max(r[3] for r in res)
        for arm, goal, label, T, f in res:
            while not f.done():
                if self.gh.is_cancel_requested:
                    raise Canceled()
                if time.time() - t0 > T + 10:
                    raise Fail(f'{label} 시간 초과')
                fb(min((time.time() - t0) / Tmax, 1.0))
                time.sleep(0.05)
        self._act().clear()
        self.sleep(self.settle)
        worst = 0.0
        for arm, goal, label, T, _ in res:
            e = np.degrees(goal - self.q(arm))
            err = float(np.max(np.abs(e)))
            worst = max(worst, err)
            self.get_logger().info(f'{arm} 도착 오차 {err:.2f}° (J{int(np.argmax(np.abs(e))) + 1})')
            if err > self.max_err:
                raise Fail(f'{label} 도착 오차 {err:.1f}° > {self.max_err}°')
        return worst

    def gripper(self, arm, target, fast):
        cli = self.grip[arm]
        if not cli.wait_for_server(timeout_sec=3.0):
            raise Fail(f'/{arm}_gripper_controller/gripper_cmd 없음')
        cur = self.state.get(f'openarm_{arm}_finger_joint1', target)
        steps = 1 if fast else max(1, int(abs(target - cur) / self.grip_step))
        for p in np.linspace(cur, target, steps + 1)[1:]:
            g = GripperCommand.Goal()
            g.command.position = float(p)
            g.command.max_effort = 10.0
            cli.send_goal_async(g)
            self.sleep(self.grip_dt)
        self.sleep(0.3)

    def cartesian(self, g, fb):
        script = self.cart_script or os.path.join(get_package_share_directory('openarm_robot_tools'),
                                                  'scripts', 'cartesian.py')
        if not os.path.exists(script):
            raise Fail(f'cartesian 스크립트 없음: {script}')
        self.use(g.arm or 'right', 'jtc')
        cmd = [SYS_PY, script, '--arm', g.arm or 'right', '--start', g.ref_pose, '--goal', g.pose,
               '--lift', str(g.lift), '--file', self.poses_file, '--yaw-dir', g.yaw_dir or 'short',
               '--min-frac', str(self.min_frac), '--speed', str(g.speed or 0.2), '--yes']
        self.get_logger().info(' '.join(cmd[1:]))
        p = subprocess.Popen(cmd, env=no_venv_env())
        self._act().append(p)
        t0 = time.time()
        while p.poll() is None:
            if self.gh.is_cancel_requested:
                p.terminate()
                p.wait(timeout=5)
                raise Canceled()
            fb(min((time.time() - t0) / 15.0, 0.95))
            time.sleep(0.1)
        self._act().clear()
        if p.returncode != 0:
            raise Fail(f'Cartesian 실패 (exit {p.returncode}) — move_group 실행·계획 달성률 확인')
        # 7자유도라 관절 구성이 저장값과 달라도 손끝은 맞음 → 관절 오차로 실패 처리 안 함

    def tilt(self, g, fb):
        arm = g.arm or 'right'
        _, a = self.pose(g.pose, arm)
        _, b = self.pose(g.ref_pose, arm)
        base = self.q(arm)
        d = a - b                                       # 지금 관절 구성 기준으로 같은 만큼
        i = int(np.argmax(np.abs(d)))
        name = joints(arm)[i]
        e0 = self._mean_effort(name)
        self.move_many([(arm, base + d, f'{g.pose} 만큼 기울이기', g.vel or 0.3)], lambda p: fb(p * 0.4))
        self.sleep(g.hold)
        self.move_many([(arm, base, '원위치', None)], lambda p: fb(0.5 + p * 0.4))
        self.sleep(0.5)
        e1 = self._mean_effort(name)
        return f'{name} 토크 전 {e0:+.3f} / 후 {e1:+.3f} Nm (차이 {e1 - e0:+.3f})'

    def _mean_effort(self, name, t=0.5):
        vals, end = [], time.time() + t
        while time.time() < end:
            if name in self.effort:
                vals.append(self.effort[name])
            time.sleep(0.01)
        return float(np.mean(vals)) if vals else float('nan')

    # ------------------------------------------------------------ action
    @staticmethod
    def arms_of(g):
        if g.skill == 'both':
            return ARMS
        if g.skill == 'has_pose':
            return ()
        return (g.arm or 'right',) if g.skill in ('cartesian', 'tilt') else (g.arm,) if g.arm in ARMS else ()

    def on_goal(self, g):
        if g.skill == 'joint' and not g.arm:
            return GoalResponse.REJECT          # joint 는 arm 을 꼭 채울 것 (팔별 잠금)
        busy = any(self.locks[a].locked() for a in self.arms_of(g))
        return GoalResponse.REJECT if busy else GoalResponse.ACCEPT

    def on_cancel(self, gh):
        for h in list(self.active.get(bytes(gh.goal_id.uuid), [])):
            if hasattr(h, 'cancel_goal_async'):
                h.cancel_goal_async()
        return CancelResponse.ACCEPT

    def execute(self, gh):
        g = gh.request
        locks = [self.locks[a] for a in self.arms_of(g)]
        for lk in locks:
            lk.acquire()
        try:
            return self._execute(gh, g)
        finally:
            for lk in locks:
                lk.release()

    def _execute(self, gh, g):
        self.tl.gh = gh
        res = ArmMove.Result()

        def fb(p, s='running'):
            gh.publish_feedback(ArmMove.Feedback(state=s, progress=float(p)))
        try:
            msg = self.run(g, fb, res)
            res.ok, res.message = True, msg or 'ok'
            if g.arm in ARMS:
                res.q = self.q(g.arm).tolist()
            gh.succeed()
        except Canceled:
            res.ok, res.message = False, 'canceled'
            gh.canceled()
        except Exception as e:  # noqa: BLE001
            res.ok, res.message = False, str(e)
            if g.skill != 'has_pose':
                self.get_logger().error(f'{g.skill} 실패: {e}')
            gh.abort()
        finally:
            self.active.pop(bytes(gh.goal_id.uuid), None)
            self.tl.gh = None
        return res

    def run(self, g, fb, res):
        s = g.skill
        if s == 'joint':
            if g.pose:
                arm, q = self.pose(g.pose, g.arm)
            elif len(g.values) == 7:                # 저장 안 한 관절값 (mission 이 시작 때 잰 자세 등)
                arm, q = g.arm, np.array(g.values, float)
            else:
                raise Fail('joint: pose 또는 values(7) 필요')
            res.err_deg = self.move_many([(arm, q, g.pose or 'values', g.vel)], fb)
        elif s == 'both':
            _, ql = self.pose(g.pose, 'left')
            _, qr = self.pose(g.pose2, 'right')
            res.err_deg = self.move_many([('left', ql, g.pose, g.vel), ('right', qr, g.pose2, g.vel)], fb)
        elif s == 'offset':
            q = self.q(g.arm)
            q[g.joint - 1] += np.radians(g.value)
            res.err_deg = self.move_many([(g.arm, q, f'J{g.joint} {g.value:+.0f}°', g.vel)], fb)
        elif s == 'cartesian':
            self.cartesian(g, fb)
        elif s == 'tilt':
            return self.tilt(g, fb)
        elif s == 'grip':
            self.gripper(g.arm, g.value, g.fast)
        elif s == 'mode':
            self.use(g.arm, 'jtc' if g.controller == 'jtc' else 'fwd')
        elif s == 'has_pose':                       # 자세가 저장돼 있는지만 확인 (mission 이 선택 자세 판단)
            if g.pose not in self.poses():
                raise Fail(f'없음: {g.pose}')
        else:
            raise Fail(f'모르는 skill: {s}')
        return ''


def main():
    rclpy.init()
    n = ArmNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
