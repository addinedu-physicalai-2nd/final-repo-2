"""도킹 노드 공통 (12-15 D104): 마커·odom·팔 상태 받기, 멈춰서 여러 장 재기, 줄 따라 곧게, 제자리 회전, 도킹 서버 부르기.
dock_teach (가르치기) 와 dock_assembly (도킹) 가 같이 씀. 계산은 dock_core (ROS 없음, 시험 있음).
바퀴는 /cmd_vel_dock 하나 (twist_mux 55: 팔 작업 잠금 60·"멈춰" 잠금 255 에 막힘).
"""
import collections
import json
import math
import os
import threading
import time

import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from mobile_robot_docking import dock_core as dc



def log(icon, text):
    print(f'{time.strftime("%H:%M:%S")}  {icon} {text}', flush=True)


def rec_of(msg):
    p, q = msg.pose.position, msg.pose.orientation
    r = dc.quat_to_rpy((q.x, q.y, q.z, q.w))
    return {'x': p.x, 'y': p.y, 'z': p.z, 'roll': r[0], 'pitch': r[1], 'yaw': r[2]}


def snaps_dir():
    d = os.path.expanduser('~/dock_snaps')
    os.makedirs(d, exist_ok=True)
    return d


def save_json(path, data):
    if os.path.exists(path):
        os.replace(path, path + '.bak')
    with open(path, 'w') as f:
        json.dump(data, f, indent=1, ensure_ascii=False)


def installed_cam():
    """설치된 config/docking_assembly.yaml 의 카메라 값 (dock_make_config 가 씀). 없으면 D100 값."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        d = yaml.safe_load(open(get_package_share_directory('mobile_robot_docking') + '/config/docking_assembly.yaml'))
        p = d['dock_assembly']['ros__parameters']
        return float(p['cam_x']), float(p['cam_z']), float(p['cam_pitch_deg'])
    except Exception:                                    # noqa: BLE001
        return 0.13, 0.61, 36.0


class DockBase(Node):
    def __init__(self, name):
        super().__init__(name)
        cx, cz, cp = installed_cam()
        p = self.declare_parameter
        self.cam = (p('cam_x', cx).value, 0.0, p('cam_z', cz).value)
        self.cam_pitch = p('cam_pitch_deg', cp).value
        self.cam_q = dc.camera_quat(self.cam_pitch)
        self.speed = p('speed', 0.03).value
        # 팔 없이 도킹만 시험 (12-15 D105): false 면 팔 상태가 안 와도 시작. 팔 상태가 오는데 idle 이 아니면 그래도 거부 (wheel_guard use_arm 과 같은 원칙)
        self.need_arm = p('need_arm', True).value
        self.odom_stale = p('odom_stale', 0.5).value     # 빅핑키 /odom 이 이만큼 안 오면 바퀴를 세움

        self.lock = threading.Lock()
        self.last = {'ceiling': None, 'table': None}     # (msg, 받은 시각)
        # 받은 사진 전부 (D107): 루프가 가끔 들여다보면 몰려 온 사진 중 마지막만 보여 빠짐 → 콜백에서 쌓고 drain() 으로 꺼냄
        self.hist = {'ceiling': collections.deque(maxlen=4000), 'table': collections.deque(maxlen=4000)}
        self.hist_i = {'ceiling': 0, 'table': 0}         # drain 한 개수 (전체 기준)
        self.hist_n = {'ceiling': 0, 'table': 0}         # 받은 개수 (전체 기준)
        self.loop_gap = 0.0                              # 주 루프가 가장 길게 멈춘 시간 (tick() 으로 잼)
        self._tick_t = None
        self.stage = ''                                  # 도킹 서버로 넘길 마커 ('ceiling' 일 때만)
        self.odom, self.odom_rx = None, 0.0
        self.odom_n, self.odom_gap = 0, 0.0              # 받은 개수, 지금까지 가장 긴 간격 (끊겨 멈출 때 원인 보기)
        self.arm = None
        self.create_subscription(PoseStamped, '/dock/marker/ceiling', lambda m: self.on_marker('ceiling', m), 10)
        self.create_subscription(PoseStamped, '/dock/marker/table', lambda m: self.on_marker('table', m), 10)
        # /odom 은 best effort (12-15 D106 실기): reliable 은 와이파이에서 빠진 패킷을 다시 받을 때까지 뒤 메시지가 줄 서서
        # 우리 노드에만 0.5초 넘는 공백 (같은 때 best effort 인 ros2 topic hz 는 최대 0.26초). 바퀴 위치는 최신 하나만 있으면 됨
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/arm/state', self.on_arm, 10)
        self.pub_det = self.create_publisher(PoseStamped, '/detected_dock_pose', 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_dock', 10)
        self.ac, self.goal = None, None

    # ---------- 받기 ----------
    def on_marker(self, which, m):
        with self.lock:
            t = time.time()
            self.last[which] = (m, t)
            self.hist[which].append((m, t))
            self.hist_n[which] += 1
            forward = which == self.stage
        if forward:
            self.pub_det.publish(m)

    def on_odom(self, m):
        now = time.time()
        if self.odom_n:
            self.odom_gap = max(self.odom_gap, now - self.odom_rx)
        self.odom, self.odom_rx, self.odom_n = m, now, self.odom_n + 1

    def on_arm(self, m):
        self.arm = m.data

    def fresh(self, which, since=None, age=0.3):
        with self.lock:
            v = self.last[which]
        if v is None or time.time() - v[1] > age or (since is not None and v[1] <= since):
            return None
        return v

    def drain(self, which):
        """지난 drain 뒤로 받은 사진 전부 [(msg, 받은 시각)] (몰려 와도 빠짐없이)."""
        with self.lock:
            n_new = self.hist_n[which] - self.hist_i[which]
            out = list(self.hist[which])[-n_new:] if n_new > 0 else []
            self.hist_i[which] = self.hist_n[which]
        return out

    def tick(self):
        """주 루프 한 바퀴마다 부름: 가장 길게 멈춘 시간을 잼 (실행기·CPU 때문에 멈추는지 보기)."""
        now = time.time()
        if self._tick_t is not None:
            self.loop_gap = max(self.loop_gap, now - self._tick_t)
        self._tick_t = now

    def last_t(self, which):
        with self.lock:
            v = self.last[which]
        return v[1] if v else None

    def odom_se2(self):
        if self.odom is None:
            raise RuntimeError('/odom 이 안 옴 (빅핑키 bringup 확인)')
        age = time.time() - self.odom_rx
        if age > self.odom_stale:
            self.stop_wheels()
            raise RuntimeError(f'/odom 이 {age:.2f}초 끊김 (한도 {self.odom_stale}초) → 멈춤. 지금까지 {self.odom_n}개 받음, '
                               f'그 전 가장 긴 간격 {self.odom_gap:.2f}초, 이 노드 루프가 가장 길게 멈춘 시간 {self.loop_gap:.2f}초')
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return dc.se2(p.x, p.y, dc.q_yaw(np.array([q.x, q.y, q.z, q.w])))

    def arm_ok(self):
        """팔 때문에 막을지: need_arm 이면 idle 이어야, 아니면 상태가 들어올 때만 idle 이어야."""
        if self.arm is None:
            return not self.need_arm
        return self.arm == 'idle'

    def wait_ready(self, timeout=3.0):
        """팔 (need_arm 이면 idle) + /odom 이 와야 시작."""
        t_end = time.time() + timeout
        while (self.arm is None or self.odom is None) and time.time() < t_end:
            time.sleep(0.1)
        if self.odom is None:
            log('⛔', '/odom 이 안 옴 (빅핑키 bringup 확인)')
            return False
        if not self.arm_ok():
            log('⛔', f'팔이 idle 이 아님 ({self.arm}) → "핑키야, 제자리로 가" 뒤 다시'
                + ('' if self.arm else ' (팔 없이 시험이면 -p need_arm:=false)'))
            return False
        if self.arm is None:
            log('🦾', '팔 상태 없음 → 팔 없이 도킹 (need_arm:=false). 멈춤은 Ctrl+C')
        return True

    # ---------- 재기 ----------
    def measure(self, which, frames=15, timeout=3.0, settle=0.3):
        """멈춘 채 새 사진 frames 장 → 중앙값 + 흔들림 (dc.rec_stats). 절반도 못 모으면 None."""
        self.stop_wheels()
        time.sleep(settle)
        self.drain(which)                                # 멈추기 전 사진은 버림
        recs, t_end = [], time.time() + timeout
        while len(recs) < frames and time.time() < t_end:
            recs += [rec_of(m) for m, _ in self.drain(which)]
            time.sleep(0.02)
        recs = recs[:frames]
        if len(recs) < max(3, frames // 2):
            return None
        return dc.rec_stats(recs)

    # ---------- 움직이기 ----------
    def stop_wheels(self):
        for _ in range(5):
            self.pub_cmd.publish(Twist())
            time.sleep(0.02)

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_cmd.publish(t)

    def drive_lane(self, goal, forward=True, stop_at=0.0, max_dist=1.3, steer_deg=6.0, live=None, speed=None):
        """goal 을 지나는 줄을 따라 곧게. 앞으로면 남은 거리 ≤ stop_at 까지, 뒤로면 ≥ stop_at 까지.
        live = 가르친 테이블 마커 기록: 앞으로 가는 중 새 id10 사진으로 goal 을 0.15 씩 고침 (가까울수록 믿을 만함).
        반환: 마지막 goal."""
        speed = speed or self.speed
        p0 = self.odom_se2()
        live_t = None
        while True:
            p = self.odom_se2()
            if math.hypot(p[0] - p0[0], p[1] - p0[1]) > max_dist:
                self.stop_wheels()
                raise RuntimeError(f'{max_dist * 100:.0f} cm 넘게 감 → 멈춤')
            if live is not None and forward:
                v = self.fresh('table', age=0.15)
                if v and v[1] != live_t:
                    live_t = v[1]
                    g2 = dc.goal_from_marker(p, rec_of(v[0]), live, self.cam, self.cam_q)
                    dth = math.atan2(math.sin(g2[2] - goal[2]), math.cos(g2[2] - goal[2]))
                    goal = dc.se2(goal[0] + 0.15 * (g2[0] - goal[0]), goal[1] + 0.15 * (g2[1] - goal[1]), goal[2] + 0.15 * dth)
            remain, _, _ = dc.lane_offset(p, goal)
            if (forward and remain <= stop_at) or (not forward and remain >= stop_at):
                self.stop_wheels()
                return goal
            v = speed if forward else -speed
            left = abs(remain - stop_at)
            if left < 0.05:
                v = math.copysign(max(0.012, speed * left / 0.05), v)        # 끝 5 cm 천천히
            v, w = dc.lane_cmd(p, goal, v, steer_max_deg=steer_deg)
            self.send(v, w)
            self.tick()
            time.sleep(0.02)

    def turn_to(self, heading, tol=math.radians(0.3), timeout=8.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            th = self.odom_se2()[2]
            e = math.atan2(math.sin(heading - th), math.cos(heading - th))
            if abs(e) < tol:
                break
            w = max(-0.2, min(0.2, 1.5 * e))
            if abs(w) < 0.05:
                w = math.copysign(0.05, e)
            self.send(0.0, w)
            time.sleep(0.02)
        self.stop_wheels()

    # ---------- 도킹 서버 (천장 정렬) ----------
    def dock_server(self, dock_id, stage):
        from nav2_msgs.action import DockRobot
        if self.ac is None:
            self.ac = ActionClient(self, DockRobot, '/dock_robot')
        with self.lock:
            self.stage = stage
        try:
            if not self.ac.wait_for_server(timeout_sec=5.0):
                raise RuntimeError('도킹 서버(/dock_robot)가 없음: docking.launch 를 켰는지')
            g = DockRobot.Goal()
            g.use_dock_id, g.dock_id, g.navigate_to_staging_pose = True, dock_id, False
            fut = self.ac.send_goal_async(g)
            while not fut.done():
                time.sleep(0.05)
            self.goal = fut.result()
            if not self.goal.accepted:
                raise RuntimeError(f'{dock_id} 거절됨')
            res = self.goal.get_result_async()
            while not res.done():
                time.sleep(0.05)
            r = res.result().result
            return bool(r.success), int(r.error_code)
        finally:
            self.goal = None
            with self.lock:
                self.stage = ''

    def cancel(self):
        if self.goal is not None:
            self.goal.cancel_goal_async()
        self.stop_wheels()


def spin_and_run(node_cls):
    """노드를 돌리며 run() 한 번. Ctrl+C·에러 = 도킹 취소 + 바퀴 0."""
    import sys

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = node_cls()
    # 하나짜리 (D107): MultiThreadedExecutor 는 CPU 수만큼 스레드가 GIL 을 다퉈 콜백이 몰려 처리됨 (실기: 마커 15→8장/초, 0.6초 멈춤)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        log('🛑', '멈춤 (Ctrl+C)')
        node.cancel()
    except Exception as e:                                 # noqa: BLE001 — 무엇이든 바퀴는 세움
        log('⛔', str(e))
        node.cancel()
    finally:
        node.stop_wheels()
        ex.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)
