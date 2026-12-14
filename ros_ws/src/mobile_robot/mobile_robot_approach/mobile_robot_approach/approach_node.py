"""손 든 사람에게 다가간다. 카메라로 방향, 라이다로 거리.

구독  /person/target  (mobile_robot_interfaces/PersonTarget)  ← raised_hand_node
      /scan_filtered  (sensor_msgs/LaserScan)              ← 빅핑키 bringup
발행  /cmd_vel        (geometry_msgs/Twist)    dry_run=false 일 때만 (cmd_topic 파라미터로 변경, robot.launch 는 /cmd_vel_follow)
      /follow/cmd_vel_preview                  dry_run=true 일 때 (로봇 안 움직임)
      /follow/state   (std_msgs/String)
      /robot/say      (std_msgs/String)         작업자에게 알릴 말 (예: "작업 중이에요"). 스피커 노드가 생기면 읽어 준다
구독  /arm/state      (std_msgs/String)         ← mobile_robot_arm arm_bridge
서비스 /follow/enable (std_srvs/SetBool)        켜기/끄기. 기본은 꺼짐

안전
- 기본 꺼짐 + 기본 dry_run. 둘 다 풀어야 로봇이 움직인다
- 대상이 0.5초 넘게 안 보이면 정지
- 라이다가 0.5초 넘게 안 오면 전진하지 않음 (회전만)
- 앞 통로에 block_distance보다 가까운 물체가 있으면 전진 정지 (다가가는 대상 사람은 빼고 셈:
  예전엔 사람 자신을 장애물로 세어 1 m 쯤에서 BLOCKED 로 섰음)
- 정지 거리 = 건넴 거리 D (give_sweep 이 ~/give_grid.json 에 적음, 켤 때마다 다시 읽음). 없으면 stop_distance
- 속도: 멀리서 0.15 m/s, 1.0 m부터 감속해 0.5 m 앞에서 0.05 m/s로 정지, 회전 최대 0.4 rad/s
  (빅핑키 bringup의 가속 제한 0.4 m/s² 도 같이 걸려서 출발·정지가 부드럽다)
- 빅핑키 bringup에 cmd_vel 0.5초 타임아웃이 있어서, 이 노드가 죽어도 로봇은 선다
- 팔이 작업 중(받쳐줘로 트레이를 들고 있거나 떼고·돌려놓는 중)이면 움직이지 않는다
  · 그때 켜기 요청("이리 와")이 오면 거절하고 /robot/say 로 "작업 중"을 알린다
  · 따라가는 중에 팔이 작업을 시작하면 멈추고 꺼진다
  · /arm/state 가 arm_state_timeout 넘게 안 오면 (팔 노드를 안 켰으면) 막지 않는다
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from mobile_robot_interfaces.msg import PersonTarget

from mobile_robot_common.geometry import load_handover_dist, find_person, front_clearance, scan_to_points
from .smooth import ApproachSession, SmoothFollower


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def approach_event(s):
    """이리 와 상태 → 터미널 한 줄 (icon, text) 또는 None (테스트 가능)."""
    kind, rest = (s.split(' ', 1) + [''])[:2]
    table = {'APPROACH': ('🚗', f'손 든 분께 가는 중 ({rest})'), 'BLOCKED': ('🚧', f'앞이 막혀서 멈춤 ({rest})'),
             'ARRIVED': ('🚗', f'도착 ({rest})'), 'NO_TARGET': ('👀', '손 든 사람을 찾는 중'),
             'TURN_ONLY': ('↪️', f'방향만 맞추는 중 — 라이다로 거리를 못 잼 ({rest})'),
             'LOST': ('👀', '사람을 놓침'), 'TIMEOUT': ('⚠️', '사람을 못 찾아 멈춤'),
             'ARM_BUSY': ('🦾', '팔 작업 중이라 멈춤'),
             'DONE': ('✅', f'도착해서 멈춤 ({rest}, 다시 오려면 "이리 와")'), 'NOT_FOUND': ('⚠️', '손 든 사람을 못 찾아 멈춤')}
    return table.get(kind)


class ApproachNode(Node):
    def __init__(self):
        super().__init__('approach_node')
        p = self.declare_parameter
        self.dry_run = p('dry_run', True).value
        self.enabled = p('start_enabled', False).value
        self.base_frame = p('base_frame', 'base_link').value
        # 노트북 카메라의 base_link 기준 위치·방향 (빅핑키에 올린 뒤 실측해서 넣기)
        self.cam_x = p('camera_x', 0.0).value
        self.cam_y = p('camera_y', 0.0).value
        self.cam_yaw = math.radians(p('camera_yaw_deg', 0.0).value)
        self.stop_dist = p('stop_distance', 0.5).value        # 사람 앞 정지 거리 [m] (D 가 없을 때)
        self.block_dist = p('block_distance', 0.25).value     # 앞 통로 장애물 정지 [m] (front_x 0.35 부터)
        self.use_d = p('use_handover_dist', True).value       # 보정 파일의 건넴 거리 D 에서 멈춤
        # 사람에게 다가가는 속도 (SR-17: 1.0 m부터 감속, 0.5 m 정지)
        self.max_lin = p('max_linear', 0.15).value        # 멀리 있을 때 [m/s]
        self.min_lin = p('min_linear', 0.05).value        # 정지 직전 [m/s]
        self.slow_dist = p('slow_distance', 1.0).value    # 이 거리부터 감속 [m]
        self.max_ang = p('max_angular', 0.4).value        # [rad/s]
        self.k_ang = p('k_angular', 1.2).value
        self.turn_first = math.radians(p('turn_first_deg', 20.0).value)  # 이보다 틀어져 있으면 제자리 회전만
        self.timeout = p('timeout', 0.5).value
        scan_topic = p('scan_topic', '/scan_filtered').value
        # 이 상태일 때는 팔이 작업 중이라 주행 금지 (idle, offline 은 허용)
        self.arm_busy_states = set(p('arm_busy_states', ['moving_support', 'supporting', 'moving_done',
                                                         'moving_run', 'moving_policy', 'holding', 'tracking', 'stopped',
                                                         'error']).value)
        self.arm_timeout = p('arm_state_timeout', 2.0).value
        self.arm_state = ''
        self.arm_t = 0.0

        self.target = None
        self.target_t = 0.0
        self.enable_t = 0.0                                  # 켠 시각: 이보다 먼저 찍힌 화면의 대상은 안 씀
        self.scan = None
        self.scan_t = 0.0
        self.scan_tf = None
        self.state = ''

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(PersonTarget, '/person/target', self.on_target, 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        # 실제 주행 출력 토픽. robot.launch 에서는 /cmd_vel_follow 로 바꿔서 twist_mux 를 거치게 한다
        cmd_topic = p('cmd_topic', '/cmd_vel').value
        out_topic = '/follow/cmd_vel_preview' if self.dry_run else cmd_topic
        self.pub_cmd = self.create_publisher(Twist, out_topic, 10)
        self.pub_state = self.create_publisher(String, '/follow/state', 10)
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.create_subscription(String, '/arm/state', self.on_arm, 10)
        self.create_service(SetBool, '/follow/enable', self.on_enable)
        # 부드럽게: 필터·데드밴드·연속 감속·잠깐 놓쳐도 유지·히스테리시스·가속도 제한 (smooth.py)
        self.ctrl = SmoothFollower(
            stop_dist=self.stop_dist, slow_dist=self.slow_dist, max_lin=self.max_lin, min_lin=self.min_lin,
            max_ang=self.max_ang, k_ang=self.k_ang,
            restart_margin=p('restart_margin', 0.15).value,          # 멈춘 뒤 이만큼 더 멀어져야 다시 출발 [m]
            deadband_deg=p('heading_deadband_deg', 4.0).value,       # 이 안쪽 흔들림은 무시 [deg]
            full_stop_heading_deg=p('full_stop_heading_deg', 45.0).value,  # 이만큼 틀어지면 전진 0 (제자리 회전)
            tau_dist=p('filter_tau_dist', 0.25).value, tau_heading=p('filter_tau_heading', 0.3).value,
            hold=p('hold_time', 0.8).value,                          # 놓쳐도 이 시간 동안은 마지막 추정으로
            lin_acc=p('lin_acc', 0.25).value, lin_dec=p('lin_dec', 0.5).value,   # [m/s^2]
            ang_acc=p('ang_acc', 1.0).value, ang_dec=p('ang_dec', 2.0).value,    # [rad/s^2]
            block_dist=self.block_dist)
        # 한 번만 오기 (D78): 도착(방향 맞춤까지)·못 찾음·놓침이면 스스로 끔
        self.session = ApproachSession(p('search_timeout', 10.0).value, p('lost_timeout', 3.0).value, p('align_max', 2.0).value)
        self.period = 0.05
        self.zero_sent = 0
        self.create_timer(self.period, self.step)
        self.get_logger().info(
            f'출력: {out_topic}  ({"dry_run: 로봇 안 움직임" if self.dry_run else "실제 주행"}), '
            f'{"켜짐" if self.enabled else "꺼짐 — /follow/enable 로 켜기"}')

    # ---------- 입력 ----------
    def on_target(self, msg):
        # 켜기 전에 찍힌 화면의 결과는 버림 (12-10 실기: "멈춰" 뒤 다시 "이리 와" 하면 새로 고르기 전의 예전 대상으로
        # 한 번 출발 → 놓친 뒤에도 hold 0.8초 동안 반 속도로 감). stamp 가 0 이면(시각 없음) 받은 시각으로
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if (stamp or time.time()) < self.enable_t:
            return
        self.target = msg
        self.target_t = time.time()

    def on_scan(self, msg):
        if self.scan_tf is None:
            try:
                t = self.tf_buf.lookup_transform(self.base_frame, msg.header.frame_id, Time(),
                                                 timeout=Duration(seconds=0.1))
            except Exception as e:
                # 켠 직후엔 빅핑키의 TF(robot_state_publisher)가 아직 안 와서 잠깐 없는 게 정상 → 5초 넘게 없을 때만 경고
                self.tf_wait = getattr(self, 'tf_wait', None) or time.time()
                if time.time() - self.tf_wait > 5.0:
                    self.get_logger().warn(f'라이다 TF 없음 (빅핑키 bringup 의 robot_state_publisher 확인): {e}',
                                           throttle_duration_sec=10.0)
                return
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.scan_tf = (t.transform.translation.x, t.transform.translation.y, yaw)
            self.get_logger().info(f'라이다 위치 (base_link 기준) x={self.scan_tf[0]:.3f} '
                                   f'y={self.scan_tf[1]:.3f} yaw={math.degrees(yaw):.0f}°')
        self.scan = msg
        self.scan_t = time.time()

    def on_arm(self, msg):
        self.arm_state = msg.data
        self.arm_t = time.time()

    def arm_busy(self):
        return time.time() - self.arm_t < self.arm_timeout and self.arm_state in self.arm_busy_states

    def say(self, text):
        self.get_logger().info(f'말하기: {text}')
        self.pub_say.publish(String(data=text))

    def on_enable(self, req, res):
        if req.data and self.arm_busy():
            self.say('작업 중이에요. 트레이를 받치고 있어서 지금은 갈 수 없어요. "됐어" 하면 갈게요.')
            res.success = False
            res.message = f'팔 작업 중 ({self.arm_state})'
            return res
        self.enabled = req.data
        if self.enabled:
            self.enable_t, self.target = time.time(), None    # 예전 대상 버림 (새로 고른 사람만 따라감)
            self.session.start(self.enable_t)
        if self.enabled:                       # 켤 때마다 D 를 다시 읽음 (보정을 새로 해도 robot 재시작 필요 없음)
            d = load_handover_dist() if self.use_d else None
            self.ctrl.stop_dist = d or self.stop_dist
            self.get_logger().info(f'정지 거리 {self.ctrl.stop_dist:.2f} m ({"건넴 거리 D" if d else "기본값"})')
        self.ctrl.reset()
        if not self.enabled:
            self.publish(0.0, 0.0)
        res.success = True
        res.message = '켜짐' if self.enabled else '꺼짐'
        return res

    # ---------- 제어 ----------
    def publish(self, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub_cmd.publish(t)

    def event(self, icon, text):
        """터미널 한 줄 사건 (event_console 이 찍음)."""
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': self.get_name()}, ensure_ascii=False)))

    def set_state(self, s):
        if s.split()[0] != (self.state or '').split(' ')[0]:      # 종류가 바뀔 때만 로그 (숫자 변화는 토픽으로)
            self.get_logger().info(f'상태: {s}')
            ev = approach_event(s)
            if ev:
                self.event(*ev)
        self.state = s
        self.pub_state.publish(String(data=s))

    def finish(self, end):
        self.enabled = False
        self.ctrl.reset()
        for _ in range(3):
            self.publish(0.0, 0.0)
        if end == 'arrived':
            self.set_state('DONE ' + self.state.split(' ', 1)[-1])
            self.say('도착했어요.')
        elif end == 'not_found':
            self.set_state('NOT_FOUND')
            self.say('손 든 분을 못 찾았어요. 손을 들고 다시 불러 주세요.')
        else:
            self.set_state('LOST')
            self.say('손 든 분을 놓쳐서 멈췄어요.')

    def step(self):
        now = time.time()
        if not self.enabled:
            self.set_state('OFF')
            return
        if self.arm_busy():
            self.enabled = False
            self.publish(0.0, 0.0)
            self.set_state(f'ARM_BUSY {self.arm_state}')
            self.say('팔 작업을 시작해서 멈출게요.')
            return
        tg = self.target
        heading = dist = None
        clear = math.inf
        if tg is not None and tg.found and now - self.target_t <= self.timeout:
            ray = self.cam_yaw + tg.bearing          # base_link 기준 카메라→사람 방향
            heading = ray                            # 라이다로 못 찾으면 카메라 방향만
            if self.scan is not None and self.scan_tf is not None and now - self.scan_t < self.timeout:
                s = self.scan
                pts = scan_to_points(s.ranges, s.angle_min, s.angle_increment,
                                     s.range_min, s.range_max, self.scan_tf)
                person = find_person(pts, (self.cam_x, self.cam_y), ray)
                clear = front_clearance(pts, exclude=person)        # 대상 사람은 장애물이 아님
                if person is not None:
                    px, py = person
                    dist, heading = math.hypot(px, py), math.atan2(py, px)

        lin, ang, state = self.ctrl.step(now, self.period, dist=dist, heading=heading, clear=clear)
        self.set_state(state)
        end = self.session.update(now, state.split()[0], ang)   # 한 번만 오기 (D78). 다시 오려면 "이리 와" 다시
        if end:
            self.finish(end)
            return
        # 멈춰 있는 동안 0 을 계속 보내면 twist_mux 에서 아래 순위(Nav2)를 막으니, 0 은 몇 번만 보낸다
        if lin == 0.0 and ang == 0.0:
            self.zero_sent += 1
            if self.zero_sent > 5:
                return
        else:
            self.zero_sent = 0
        self.publish(lin, ang)


def main():
    # 기본 설정이면 Ctrl+C를 누르는 순간 rclpy가 먼저 통신을 끊어 버려서,
    # 마지막 정지 명령이 로봇에 못 간다. 그래서 Ctrl+C를 직접 받아 정지 명령을 보낸 뒤 끈다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ApproachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.enabled = False
        for _ in range(5):                 # 한 번은 유실될 수 있으니 여러 번
            node.publish(0.0, 0.0)
            time.sleep(0.05)
        node.get_logger().info('정지 명령 보내고 종료')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
