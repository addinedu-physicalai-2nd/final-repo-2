#!/usr/bin/env python3
"""모방학습 녹화 — ROS 방식 (D30, 로보티즈 Physical AI Tools 와 같은 구조). 화면·사람 동작은 il_record.py 와 같음.

  [노트북 터미널 A, venv 없이]  ros2 launch mobile_robot_arm_control il_hw.launch.py      (팔로워는 home 에서)
  [노트북 터미널 B, il_ros venv] python3 ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/scripts/il_record_ros.py
        --slot 1 / -n 30 / --test (저장 없이)

리더·팔로워 둘 다 ros2_control: 리더는 /leader/joint_states (힘 없음), 팔로워는 /omx 컨트롤러.
  - 팔로워가 혼자 갈 때(칸 위로·내려놓기·home): FollowJointTrajectory 액션 (천천히)
  - 따라갈 때(녹화): /omx/arm_controller/joint_trajectory 토픽에 한 점씩 (로보티즈 리더→팔로워 방식)
  - 데이터 단위는 ROS 그대로 rad (관측 = 팔로워 /omx/joint_states, 행동 = 팔로워에 보낸 값) → 실행 노드가 그대로 씀
  - 카메라는 이 프로그램이 직접 엶 (실행 노드도 같은 코드: il_common.Cameras) → 녹화·실행 화면 처리가 같음
안전: 연결할 때 힘이 빠지지 않음(ROS 드라이버). 따라가기는 리더가 맞은 뒤 녹화 구간에만, 급변·너무 깊음 멈춤,
      프레임당 제한, 끝은 home 에서 힘 빼기, Ctrl+C 는 그 자리에서 힘 유지.
"""
import argparse
import math
import os
import queue
import shutil
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from il_common import CAMS, Cameras  # noqa: E402

from mobile_robot_arm import arm_core as core  # noqa: E402
from mobile_robot_arm import il_core as c  # noqa: E402
from mobile_robot_arm.joint_units import lerobot_to_rad  # noqa: E402
from mobile_robot_arm import topics  # noqa: E402
from mobile_robot_arm.joint_units import JOINTS, rad_to_lerobot  # noqa: E402

VARIATIONS = [
    '기본 자리 (자연스럽게 놓기)',
    '왼쪽으로 30° 정도 돌려 놓기',
    '오른쪽으로 30° 정도 돌려 놓기',
    '앞뒤 뒤집기 (손잡이가 반대쪽)',
    '칸 안에서 조금 밀어 놓기 (앞/뒤/옆 중 하나)',
]
# 오픈암이 건네는 공구 4개 (12-08). 정책 하나가 4개 모두를 잡음 — 어떤 공구인지는 카메라에 보이고, task 글로도 남김
TOOLS = {'hammer': '망치', 'driver': '드라이버', 'axe': '도끼'}   # 12-19: 공구는 3개만 (커터칼 뺌, 예전 데이터의 커터칼 에피소드는 그대로)
AFTER_GRIP = 1.0
SMOOTH_T = 1.25        # go() 시간 배수 (D50: 직선 → 서서히 출발·정지, '팍' 들기)
R_DEEP = {1: 1.8, 2: 1.4}   # 칸마다 깊이 기준 = 시연 최대(1번 1.73, 2번 1.39, il_check_depth). 정책 노드는 여기까지 자르고 +0.3 넘으면 멈춤 (D45), il_run_ros 는 넘으면 멈춤
EP_MAX = 25.0
SLOW = 0.35            # 혼자 움직일 때 [rad/s]
MOVE = 0.95            # 넓은 곳 이동(home·높은 점) [rad/s] = arm_play 1.5배와 비슷 (12-18 사용자: 녹화 때도 그 속도로). 칸 위(p3)로 내려가기·위로 빼기는 SLOW
LINE = '━' * 52
NAMES_KO = {'joint1': '좌우', 'joint2': '어깨', 'joint3': '팔꿈치', 'joint4': '손목', 'joint5': '회전'}
LR = {v: k for k, v in JOINTS.items()}     # ROS 이름 → LeRobot 이름


def slot_path(d, slot):
    """칸 위로 가는 경로 pick_slot<N> (mobile_robot_arm/config/tray_seq.json)."""
    name = f'pick_slot{slot}'
    if name not in d or len(d[name]) < 3:                  # home·위·칸 위(p3) 3점이면 됨 (12-18: 쥐는 깊이 p4 는 없어도 됨)
        sys.exit(f'{name} 경로가 없거나 짧습니다 (home·경유·칸 위 3점 이상, mobile_robot_arm/config/tray_seq.json)')
    return [c.to_rad(w['q']) for w in d[name]]


def say(msg=''):
    print(msg, flush=True)


class Quit(Exception):
    pass


class Keys:
    def __init__(self):
        self.q = queue.Queue()

        def run():
            for s in sys.stdin:
                self.q.put(s.strip().lower())
            self.q.put('q')
        threading.Thread(target=run, daemon=True).start()

    def get(self):
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return None

    def wait(self):
        while True:
            k = self.get()
            if k is not None:
                return k
            time.sleep(0.05)

    def clear(self):
        while self.get() is not None:
            pass


class Stopped(Exception):
    """go() 중 멈춤 (정책 노드의 "멈춰"·취소)."""


class Arm:
    """ROS 쪽: 리더·팔로워 관절 읽기, 팔로워 움직이기."""
    def __init__(self):
        import rclpy
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import JointState
        from std_srvs.srv import SetBool
        from trajectory_msgs.msg import JointTrajectory
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('il_record_ros')
        self.f, self.f_t, self.l, self.l_t = {}, 0.0, {}, 0.0
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
        # 관절 값은 '가장 최근 것' 하나만 (줄 서서 밀리지 않게), 받는 일은 액션 응답과 따로 (서로 막지 않게)
        self.g_f, self.g_l, self.g_act = (MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup(),
                                          ReentrantCallbackGroup())
        self.node.create_subscription(JointState, topics.JOINT_STATES, self._on_f, 1, callback_group=self.g_f)
        self.node.create_subscription(JointState, topics.LEADER_JOINT_STATES, self._on_l, 1, callback_group=self.g_l)
        self.pub_arm = self.node.create_publisher(JointTrajectory, topics.ARM_JT, 10)
        self.pub_grip = self.node.create_publisher(JointTrajectory, topics.GRIPPER_JT, 10)
        self.ac_arm = ActionClient(self.node, FollowJointTrajectory, topics.ARM_FJT, callback_group=self.g_act)
        self.ac_grip = ActionClient(self.node, FollowJointTrajectory, topics.GRIPPER_FJT, callback_group=self.g_act)
        self.cli_torque = self.node.create_client(SetBool, topics.TORQUE_SRV, callback_group=self.g_act)
        self.ex = SingleThreadedExecutor()             # 파이썬 다중 스레드 실행기는 느려 100Hz 를 놓침 (12-08 실기)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _on_f(self, m):
        self.f, self.f_t = dict(zip(m.name, m.position)), time.time()

    def _on_l(self, m):
        self.l, self.l_t = dict(zip(m.name, m.position)), time.time()

    def ready(self, timeout=10.0, leader=True):
        t = time.time() + timeout
        while time.time() < t:
            if all(n in self.f for n in c.NAMES) and (not leader or all(n in self.l for n in c.NAMES)):
                break
            time.sleep(0.1)
        need = [('팔로워(/omx/joint_states)', self.f)] + ([('리더(/leader/joint_states)', self.l)] if leader else [])
        miss = [w for w, d in need if not all(n in d for n in c.NAMES)]
        if miss:
            raise SystemExit('관절 값이 안 옴: ' + ', '.join(miss) + ' → 터미널 A 의 il_hw.launch.py 확인')
        if not self.ac_arm.wait_for_server(timeout_sec=5.0) or not self.ac_grip.wait_for_server(timeout_sec=5.0):
            raise SystemExit('팔로워 컨트롤러가 없음 → 터미널 A 확인')

    def follower(self, wait=1.5):
        t = time.time() + wait                       # 잠깐 끊긴 건 기다려 줌 (팔은 그 자리에서 힘 유지 중)
        while time.time() - self.f_t > 0.5 and time.time() < t:
            time.sleep(0.02)
        if time.time() - self.f_t > 0.5:
            raise RuntimeError(f'팔로워 관절 값이 끊김 ({time.time() - self.f_t:.1f}초째)')
        return dict(self.f)

    def leader(self, wait=1.0):
        t = time.time() + wait                       # 잠깐 끊긴 건 기다려 줌
        while time.time() - self.l_t > 0.5 and time.time() < t:
            time.sleep(0.02)
        if time.time() - self.l_t > 0.5:
            raise RuntimeError(f'리더 관절 값이 끊김 ({time.time() - self.l_t:.1f}초째)')
        out = dict(self.l)
        if getattr(self, 'leader_wrist', 0.0) and 'joint5' in out:   # 12-18 --leader-wrist: 리더 손목을 이만큼 더 돌린 것으로 읽음
            out['joint5'] += self.leader_wrist
        return out

    def _jt(self, names, pos, dt, smooth=False):
        """smooth: 끝 속도 0 을 같이 줌 → 컨트롤러가 직선(속도 계단) 대신 3차 곡선으로 이음 = 서서히 출발·정지 (D50).
        따라가기(stream)는 점이 계속 오므로 끄고(멈칫거림), 혼자 움직이기(go)만 켬."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        m = JointTrajectory()
        m.joint_names = list(names)
        p = JointTrajectoryPoint(positions=[float(x) for x in pos])
        if smooth:
            p.velocities = [0.0] * len(pos)
        p.time_from_start = Duration(sec=int(dt), nanosec=int((dt % 1) * 1e9))
        m.points = [p]
        return m

    def stream(self, q, grip, dt=2.0 / c.FPS):
        """따라가기: 한 점씩 (새 점이 오면 컨트롤러가 그 점으로 바꿈)."""
        self.pub_arm.publish(self._jt(c.ARM, [q[m] for m in c.ARM], dt))
        self.pub_grip.publish(self._jt(['gripper_joint_1'], [grip], dt))

    def hold_here(self, grip=None):
        cur = self.follower()
        self.stream(cur, cur['gripper_joint_1'] if grip is None else grip, dt=0.3)

    def go(self, q, grip, vel=SLOW, tol=0.25, stop=None):
        """혼자 움직임: 지금 자세 → q (팔), 그리퍼 → grip. 끝날 때까지 기다림.
        stop (정책 노드만, D40): 기다리는 중 참이면 목표를 취소하고 그 자리에서 힘 유지 → Stopped. 녹화·시험은 안 넘김 (그대로)."""
        from control_msgs.action import FollowJointTrajectory
        cur = self.follower()
        d = max(abs(q[m] - cur[m]) for m in c.ARM)
        if d > math.pi * 1.2:
            raise SystemExit('이동 거부 (한 바퀴 돌 위험)')
        dt = max(0.8, SMOOTH_T * d / vel)                 # 3차 곡선은 가장 빠를 때 평균의 1.5배 → 1.25배 시간으로 최고 속도 ≈ 1.2×vel (D50)
        futs = []
        for ac, names, pos in ((self.ac_arm, c.ARM, [q[m] for m in c.ARM]),
                               (self.ac_grip, ['gripper_joint_1'], [grip])):
            g = FollowJointTrajectory.Goal()
            g.trajectory = self._jt(names, pos, dt, smooth=True)
            futs.append(ac.send_goal_async(g))                # 팔·그리퍼 동시에
        t = time.time() + 3
        while not all(f.done() for f in futs) and time.time() < t:
            time.sleep(0.02)
        if not all(f.done() and f.result().accepted for f in futs):
            raise SystemExit('팔로워 컨트롤러가 움직임을 거절함')
        res = [f.result().get_result_async() for f in futs]
        t = time.time() + dt + 3
        while not all(r.done() for r in res) and time.time() < t:
            if stop is not None and stop():
                for f in futs:
                    f.result().cancel_goal_async()
                self.hold_here()                              # 지금 자세를 목표로 = 그 자리에서 힘 유지 (그리퍼도 지금 값)
                raise Stopped()
            time.sleep(0.02)
        # 컨트롤러의 '성공'만 믿지 않고 실제로 거기 갔는지 확인 (12-08: 힘이 꺼진 채 '성공'이 뜸)
        now = self.follower()
        # 무게 때문에 몇 단위 처지는 건 정상 → 8단위(0.25 rad) 넘게 못 갔을 때만 멈춤
        worst = max(c.ARM, key=lambda m: abs(q[m] - now[m]))
        off = abs(q[worst] - now[worst])
        if off > tol:
            raise SystemExit(f'팔이 목표에 못 감 ({worst} 차이 {c.units(off):.0f}단위). 힘이 꺼졌거나 걸린 것 같습니다.')

    def torque_on(self):
        """지금 자리에서 힘 켜기 (먼저 지금 자세를 목표로 → 켜는 순간 튀지 않게)."""
        from std_srvs.srv import SetBool
        cur = self.follower()
        self.stream(cur, cur['gripper_joint_1'], dt=0.2)
        time.sleep(0.4)
        if not self.cli_torque.wait_for_service(timeout_sec=3.0):
            raise SystemExit('힘 켜기 서비스가 없음 → 터미널 A 확인')
        fut = self.cli_torque.call_async(SetBool.Request(data=True))
        t = time.time() + 3
        while not fut.done() and time.time() < t:
            time.sleep(0.05)
        time.sleep(0.5)

    def torque_off_at_home(self, d):
        from std_srvs.srv import SetBool
        q = {LR[n]: rad_to_lerobot(LR[n], v) for n, v in self.follower().items() if n in LR}
        if not core.at_home(q, d):
            say('  팔이 home 이 아니라서 힘을 유지합니다.')
            return
        if self.cli_torque.wait_for_service(timeout_sec=2.0):
            fut = self.cli_torque.call_async(SetBool.Request(data=False))
            t = time.time() + 3
            while not fut.done() and time.time() < t:
                time.sleep(0.05)
            say('  팔 힘 OFF (home)')

    def close(self):
        try:
            self.ex.shutdown(timeout_sec=1.0)
            self.th.join(timeout=2.0)                    # 실행기가 멈춘 뒤에 정리 (안 그러면 끝날 때 core dump)
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


def make_dataset(root, repo, fps):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    feats = {
        'observation.state': {'dtype': 'float32', 'shape': (6,), 'names': list(c.NAMES)},
        'action': {'dtype': 'float32', 'shape': (6,), 'names': list(c.NAMES)},
    }
    for k in CAMS:
        feats[f'observation.images.{k}'] = {'dtype': 'video', 'shape': (480, 640, 3),
                                            'names': ['height', 'width', 'channels']}
    if os.path.exists(os.path.join(root, 'meta', 'tasks.parquet')):
        ds = LeRobotDataset(repo, root=root, vcodec='h264')
        ds.start_image_writer(num_processes=0, num_threads=4 * len(CAMS))
    else:
        shutil.rmtree(root, ignore_errors=True)
        ds = LeRobotDataset.create(repo, fps, root=root, robot_type='omx_f_ros2_control', features=feats,
                                   use_videos=True, image_writer_threads=4 * len(CAMS), vcodec='h264')
    try:
        ds.meta.metadata_buffer_size = 1
    except Exception:
        pass
    drop_unsaved(ds)
    return ds


def drop_unsaved(ds):
    try:
        ds._wait_image_writer()
        for k in ds.meta.video_keys:
            shutil.rmtree(ds._get_image_file_dir(ds.num_episodes, k), ignore_errors=True)
    except Exception as e:
        say(f'  (사진 정리 못 함: {e})')


def discard(ds):
    if ds is None:
        return
    if ds.episode_buffer and ds.episode_buffer.get('size'):
        ds.clear_episode_buffer()
    drop_unsaved(ds)


def save(ds):
    old = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        ds.save_episode(parallel_encoding=False)   # 별도 프로세스(fork)는 ROS 스레드와 섞여 멈춤
    finally:
        signal.signal(signal.SIGINT, old)


def bar(diff):
    """한 줄로 짧게, 영문·숫자만 (12-18: 한글·이모지는 글자 폭이 2라 줄이 넘어가 \\r 로 덮어쓰지 못하고 새 줄로 쌓임).
    관절 번호: 1 좌우 2 어깨 3 팔꿈치 4 손목 5 회전. OK = 맞음, 숫자 = 남은 양(단위)."""
    parts = [f'{i + 1}:' + ('OK' if abs(diff[m]) < c.MATCH_TOL else f'{abs(c.units(diff[m])):.0f}') for i, m in enumerate(c.ARM)]
    left = sum(abs(diff[m]) >= c.MATCH_TOL for m in c.ARM)
    return '[' + ' '.join(parts) + ']' + ('  ALL OK' if not left else f'  {left} left')


def main():
    import numpy as np
    ap = argparse.ArgumentParser()
    ap.add_argument('--tool', choices=list(TOOLS), help='이번에 찍을 공구 (--go-home 이면 필요 없음)')
    ap.add_argument('--slot', type=int, default=2)
    ap.add_argument('-n', '--episodes', type=int, default=15, help='이번 실행에서 찍을 개수')
    ap.add_argument('--test', action='store_true')
    ap.add_argument('--go-home', action='store_true', help='멈춘 자리에서 위로 빼고 칸 위 → home → 힘 빼기 (공구는 먼저 손으로 받기)')
    ap.add_argument('--root', default=os.path.expanduser('~/il_data'))
    ap.add_argument('--no-rest', dest='rest', action='store_false',
                    help='녹화 사이에 p2 로 안 올라가고 칸 위에서 계속 버팀 (빠르지만 어깨 과부하 위험)')
    ap.add_argument('--deep', type=float, default=None,
                    help='너무 깊음 기준 = 찍어 둔 칸 위→내려간 점(3→4) 거리의 몇 배 (기본 2번 칸 1.4, 1번 칸 1.8)')
    ap.add_argument('--open', type=float, default=56.0, help='칸 위에서 벌리는 그리퍼 값 (클수록 넓게)')
    ap.add_argument('--leader-wrist', type=float, default=0.0,
                    help='리더 손목(joint5)을 이 각도[°]만큼 더 돌린 것으로 읽음 (12-18 오픈암 트레이: 90 → 리더는 평소대로 잡아도 팔로워 집게가 손잡이를 가로지름). 팔로워·데이터는 그대로')
    a = ap.parse_args()
    if not a.go_home and not a.tool:
        sys.exit('--tool 을 주세요: ' + ' / '.join(f'{k}({v})' for k, v in TOOLS.items()))
    c.GRIP_OPEN = lerobot_to_rad('gripper', a.open)
    c.DEEP = a.deep if a.deep else R_DEEP.get(a.slot, 1.4)

    d = core.load()
    pts = slot_path(d, a.slot)
    home, p2, p3 = pts[0], pts[1], pts[2]
    p4 = pts[3] if len(pts) > 3 else None          # 쥐는 깊이 (없으면 깊이 검사 없음, 위로 빼기 = 칸 위 높이로)
    tool = a.tool or 'tool'
    tool_ko = TOOLS.get(tool, '공구')
    task = f'grasp the {tool}'

    if p4 is None:
        say('  ⚠️ 이 경로엔 쥐는 깊이(4번 점)가 없음 → 너무 깊이 검사 없음. 리더로 천천히 내려가고 트레이 바닥을 누르지 마세요.')
    say(LINE)
    say(f'  모방학습 녹화 (ROS): {a.slot}번 칸 ({tool_ko}) {"[시험: 저장 안 함]" if a.test else ""}')
    say(LINE)
    keys = Keys()
    cams = None if a.go_home else Cameras()          # home 으로 갈 때는 카메라 필요 없음
    for k, p in (cams.paths.items() if cams else []):
        say(f'  카메라 {k:5s}: {p}')
    arm = Arm()
    arm.leader_wrist = math.radians(a.leader_wrist)
    if a.leader_wrist:
        say(f'  리더 손목 +{a.leader_wrist:.0f}° 로 읽음 (리더는 평소대로, 팔로워 집게만 돌아감)')
    ds, gripping, saved = None, False, 0
    if a.go_home:
        try:
            arm.ready(leader=False)                  # 리더가 없어도 home 으로는 갈 수 있게
            arm.torque_on()
            say('  공구를 쥐고 있으면 먼저 손으로 받아 주세요.  [Enter]')
            keys.clear()                             # 전에 눌린 Enter 가 남아 바로 넘어가지 않게
            if keys.wait() != 'q':
                here = arm.follower()
                arm.go(here, c.GRIP_OPEN, tol=0.35)  # 먼저 그 자리에서 그리퍼만 열기
                arm.go(c.up_from(here, p3, p4), c.GRIP_OPEN)
                arm.go(p3, c.GRIP_OPEN)
                arm.go(p2, c.GRIP_OPEN, vel=MOVE)
                arm.go(home, c.GRIP_OPEN, vel=MOVE)
                arm.torque_off_at_home(d)
        finally:
            arm.close()
        return
    try:
        arm.ready()
        f = arm.follower()
        if not core.at_home({LR[n]: rad_to_lerobot(LR[n], v) for n, v in f.items() if n in LR}, d):
            raise SystemExit('팔로워가 home 이 아닙니다. home 에 둔 뒤 터미널 A 부터 다시 켜세요.')
        arm.torque_on()                              # 지난번 끝에 home 에서 힘을 뺐으면 다시 켬 (home 이라 안전)

        say('\n  리더 그리퍼를 활짝 연 채로 Enter')
        if keys.wait() == 'q':
            raise Quit
        g_open = arm.leader()['gripper_joint_1']
        say('  리더 그리퍼를 꽉 닫은 채로 Enter')
        if keys.wait() == 'q':
            raise Quit
        grip = c.Grip(g_open, arm.leader()['gripper_joint_1'])
        if not grip.ok:
            raise SystemExit('리더 그리퍼 열림·닫힘이 거의 같습니다. 다시 실행하세요.')

        if not a.test:
            ds = make_dataset(os.path.join(a.root, 'grasp_ros'), 'local/gongubot_grasp_ros', c.FPS)
            say(f'  저장 위치: {a.root}/grasp_ros  (전체 {ds.num_episodes}개, 공구 4개 모두 여기에)')
        ep = 0

        # 공구를 놓는 동안은 팔을 home 에서 쉬게 함: 칸 위로 뻗은 채 오래 버티면 어깨(joint2)가 과부하로 꺼짐 (12-08 두 번)
        say('\n  팔이 칸 위로 갑니다...')
        arm.go(p2, c.GRIP_OPEN, vel=MOVE)
        parked = True
        while saved < a.episodes:
            say(f'\n{LINE}\n  {tool_ko} {a.slot}번 칸  {saved + 1} / {a.episodes}   놓는 방법: {VARIATIONS[ep % len(VARIATIONS)]}\n{LINE}')
            say(f'  ① {tool_ko}를 {a.slot}번 칸에 위 방법대로 놓고 Enter   (s = 건너뛰기, q = 그만)')
            keys.clear()
            k = keys.wait()
            if k == 'q':
                break
            if k == 's':
                ep += 1
                continue
            if parked:
                arm.go(p3, c.GRIP_OPEN)
            parked = False

            say('  ② 리더 팔을 칸 위 자세로 맞추세요 (그리퍼는 연 채로, 숫자가 줄어드는 쪽으로)')
            ok_since, last, quit_now = None, 0.0, False
            while True:
                try:
                    lq = arm.leader()
                except RuntimeError:
                    print('\r\033[K     리더 값이 안 옴 → 터미널 A 의 리더 쪽 확인 (기다리는 중, q = 그만)', end='', flush=True)
                    if keys.get() == 'q':
                        quit_now = True
                        break
                    continue
                diff = {m: p3[m] - lq[m] for m in c.ARM}
                closed = grip.closed(lq['gripper_joint_1'])
                if time.time() - last > 0.2:
                    print('\r\033[K  ' + bar(diff) + ('  | OPEN GRIPPER' if closed else ''), end='', flush=True)
                    last = time.time()
                if c.matched(diff) and not closed:
                    ok_since = ok_since or time.time()
                    if time.time() - ok_since > 0.6:
                        break
                else:
                    ok_since = None
                if keys.get() == 'q':
                    quit_now = True
                    break
                time.sleep(0.03)
            if quit_now:
                say('')
                break

            say('\n  ③ ● 녹화 중 — 내려가서 손잡이를 쥐고 살짝 드세요 (r = 다시)')
            t0, latched, q_grasp, why = time.time(), None, None, ''
            sent = dict(p3)
            # 클러치 (D34·D35): 시작 순간엔 정확히 p3 (튀지 않음), 맞춘 오차(최대 4단위)는 1.5초에 걸쳐 0 으로
            # → 그 뒤엔 리더와 1:1 이라 끝까지 내려가 쥘 수 있음 (오차가 남으면 리더가 바닥에 닿아도 팔로워는 덜 내려감).
            l0 = arm.leader()
            prev = arm.leader()
            tick = 0
            while True:
                if time.time() - t0 > EP_MAX:
                    why = '시간 초과'
                    break
                tic = time.time()
                rec = tick % c.SUB == 0                         # 3번에 1번만 저장 (15 fps)
                tick += 1
                try:
                    lq = arm.leader()
                    fq = arm.follower()
                    frames = cams.read() if rec else None
                except Exception as e:
                    why = f'읽기 실패 ({e})'
                    break
                if c.jumped(prev, lq):
                    why = '리더가 갑자기 움직임 (놓쳤나요?) → 멈춤'
                    break
                prev = lq
                tq = c.clutch(p3, l0, lq, c.blend_k(time.time() - t0))   # 처음엔 p3, 1.5초에 걸쳐 리더와 1:1
                if c.depth(tq, p3, p4) > c.DEEP:
                    why = f'너무 깊이 내려감 ({c.depth(tq, p3, p4):.2f}배 > 기준 {c.DEEP}배, 트레이 바닥 보호) → 멈춤'
                    break
                if latched is None and grip.closed(lq['gripper_joint_1']):
                    latched, gripping, q_grasp = time.time(), True, dict(fq)
                    say('     쥠 ✊ (1초 뒤 끝)')
                sent = c.follow_step(sent, tq, c.STEP / c.SUB)   # 속도 제한은 그대로 (초당 같은 양)
                g = c.GRIP_FIRM if latched else c.GRIP_OPEN
                arm.stream(sent, g, dt=0.01)   # 컨트롤러 한 주기(100 Hz): 바로 그 값으로 (D32)
                if ds is not None and rec:
                    frame = {'observation.state': np.array([fq[n] for n in c.NAMES], np.float32),
                             'action': np.array([sent[m] for m in c.ARM] + [g], np.float32), 'task': task}
                    for kk, img in frames.items():
                        frame[f'observation.images.{kk}'] = img
                    ds.add_frame(frame)
                if keys.get() == 'r':
                    why = '다시 찍기 (r)'
                    break
                if latched and time.time() - latched > AFTER_GRIP:
                    break
                time.sleep(max(0.0, 1.0 / (c.FPS * c.SUB) - (time.time() - tic)))
            arm.hold_here(c.GRIP_FIRM if gripping else c.GRIP_OPEN)
            if latched is None and not why:
                why = '안 쥠'

            redo = bool(why)
            if redo:
                say(f'  ⚠ {why} → 이번 녹화는 버림')
            else:
                say('  ④ 잡혔나요?  Enter = 저장   r = 버리기')
                keys.clear()
                redo = keys.wait() == 'r'
            if ds is not None:
                if redo:
                    discard(ds)
                else:
                    say('     저장 중... (몇 초)')
                    save(ds)
            if not redo:
                saved += 1
                ep += 1
                say(f'  ✅ 저장 {saved} / {a.episodes}' if ds is not None else '  ✅ (시험이라 저장 안 함)')
            else:
                say('  ↩️ 같은 방법으로 다시')

            if gripping and q_grasp is not None:
                arm.go(q_grasp, c.GRIP_FIRM, tol=0.35)          # 공구가 바닥에 닿아 조금 덜 갈 수 있음
                arm.go(q_grasp, c.GRIP_OPEN, vel=SLOW, tol=0.35)  # 그 자리에서 열기
                gripping = False
                arm.go(c.up_from(q_grasp, p3, p4), c.GRIP_OPEN)
            else:
                arm.go(c.up_from(arm.follower(), p3, p4), c.GRIP_OPEN)
            arm.go(p3, c.GRIP_OPEN)
            if a.rest:
                arm.go(p2, c.GRIP_OPEN, vel=MOVE)        # 공구 놓는 동안 한 칸 위(p2)에서 쉬기 (몇 초, home 까지는 안 감)
                parked = True
        say(f'\n  끝: 저장 {saved}개. 팔이 home 으로 갑니다...')
        arm.go(p2, c.GRIP_OPEN, vel=MOVE)
        arm.go(home, c.GRIP_OPEN, vel=MOVE)
        arm.torque_off_at_home(d)
        say('  이제 터미널 A 를 Ctrl+C 로 끄면 됩니다.')
    except (KeyboardInterrupt, Quit, RuntimeError) as e:
        say(f'\n  멈춤{f" ({e})" if isinstance(e, RuntimeError) else ""}. 팔은 그 자리에서 힘 유지 → home 으로: 같은 명령에 --go-home')
        try:
            arm.hold_here(c.GRIP_FIRM if gripping else None)
        except Exception:
            pass
    finally:
        try:
            if ds is not None:
                discard(ds)
                ds.finalize()
        except Exception as e:
            say(f'  (데이터 정리 중 문제: {e})')
        if cams:
            cams.close()
        arm.close()


if __name__ == '__main__':
    main()
