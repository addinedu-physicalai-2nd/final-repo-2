"""바퀴 잠금·브레이크·막힘 알림 (표준 twist_mux 옆에서 도는 작은 노드).

twist_mux 가 실제로 바퀴 명령을 고르고, 이 노드는 twist_mux 가 못 하는 세 가지를 한다.
1) 잠금 만들기: /robot/stop_lock(Bool, latched), /arm/state(String) → 잠금 Bool 3개를 20Hz 로
     /wheel_lock/stop, /wheel_lock/arm_moving, /wheel_lock/arm_busy
   twist_mux 잠금은 timeout 이 있어서 이 노드가 죽으면 바퀴가 전부 막힌다 (안전 쪽).
   /arm/state 가 arm_state_timeout(1초) 넘게 끊기면 팔 잠금 둘 다 켬 (예전 mux 는 2초 뒤 풀었음 = 위험 쪽).
2) 브레이크: 잠금이 걸려 '방금까지 통과하던 입력'이 막히는 순간 /cmd_vel_brake(255)로 0 을 0.25초.
   (twist_mux 는 잠겨도 0 을 안 보냄 → 그냥 두면 빅핑키 0.5초 타임아웃까지 이전 명령으로 감)
3) 알림(보고 전용, 안전장치 아님): twist_mux 와 같은 yaml·같은 규칙으로 계산해
     /cmd_vel_mux/active (String) "통과입력 막힌이유"  ← mission_node 가 '바퀴가 안 움직임' 이유로 씀 (형식 그대로)
     /robot/event        '🚧 바퀴 막힘: mission ← 팔이 움직이는 중' (바뀔 때만, 움직이려던 입력만. 정지(0)가 막힌 건 안 알림)
   그리고 /cmd_vel 발행자가 0개(twist_mux 안 뜸)거나 2개 이상(잠금 우회)이면 경고.

파라미터
  config            twist_mux.yaml 경로 (기본: 이 패키지 config/twist_mux.yaml, twist_mux 와 같은 파일)
  use_arm (true)    false 면 /arm/state 가 없어도 팔 잠금을 걸지 않음 (robot arm:=false). 상태가 오면 규칙대로
  arm_state_timeout (1.0)  /arm/state 끊김 판단 [s] (arm_bridge 는 0.1초마다)
"""
import json
import os

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from .mux_core import Brake, Mux, arm_locks, blocked_text, load_config


def default_config():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('mobile_robot_safety'), 'config', 'twist_mux.yaml')


class WheelGuard(Node):
    def __init__(self):
        super().__init__('wheel_guard')
        p = self.declare_parameter
        path = p('config', '').value or default_config()
        self.use_arm = bool(p('use_arm', True).value)
        self.arm_timeout = float(p('arm_state_timeout', 1.0).value)
        with open(path) as f:
            sources, locks, params = load_config(yaml.safe_load(f))
        if params.get('use_stamped', True):
            self.get_logger().error(f'{path}: use_stamped 가 true → 빅핑키(Twist)와 타입이 안 맞아 바퀴가 안 움직임')
        self.mux = Mux(sources, locks)
        self.brake = Brake()
        topic = {e.name: e.topic for e in sources + locks}

        self.moving = set()   # 마지막 명령이 0 이 아닌 입력 (막힘 알림은 움직이려던 입력만)
        for s in sources:   # '언제 왔나' + 움직이려는 명령인지 (twist_mux 와 같은 판단을 하려고)
            self.create_subscription(Twist, s.topic, lambda m, n=s.name: self.on_input(n, m), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.stop = True                 # 첫 값을 받기 전엔 잠금 (command_node 가 켤 때 false 를 latched 로 보냄)
        self.create_subscription(Bool, '/robot/stop_lock', self.on_stop, latched)
        self.arm_state, self.arm_t = '', -1e9
        self.create_subscription(String, '/arm/state', self.on_arm, 10)

        self.pub_lock = {n: self.create_publisher(Bool, topic[n], 10)
                         for n in ('stop_lock', 'arm_moving', 'arm_lock')}
        self.pub_brake = self.create_publisher(Twist, topic['brake'], 10)
        self.pub_active = self.create_publisher(String, '/cmd_vel_mux/active', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.last_report, self.last_blocked, self.last_stale = None, '', False
        self.t0 = self.now()
        self.out_warned = None
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'wheel_guard 시작 (설정 {path}, 팔 {"켬" if self.use_arm else "끔 → 팔 잠금 안 걸음"})')
        if not self.use_arm:
            self.event('⚠️', '팔 잠금 꺼짐 (arm:=false). 팔 상태가 들어오면 다시 잠금')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, icon, text):
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': self.get_name()},
                                                      ensure_ascii=False)))

    def on_stop(self, m):
        if m.data != self.stop:
            self.get_logger().info('멈춤 잠금 ON' if m.data else '멈춤 잠금 OFF')
            self.event('🛑', '멈춤: 바퀴 잠금') if m.data else self.event('▶️', '바퀴 잠금 풀림')
        self.stop = bool(m.data)

    def on_input(self, name, m):
        self.mux.feed(name, self.now())
        if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3:
            self.moving.add(name)
        else:
            self.moving.discard(name)

    def on_arm(self, m):
        self.arm_state, self.arm_t = m.data, self.now()

    def tick(self):
        now = self.now()
        fresh = now - self.arm_t < self.arm_timeout
        moving, busy = arm_locks(self.arm_state, fresh, self.use_arm)
        stale = self.use_arm and not fresh
        if stale != self.last_stale and now - self.t0 > 3.0:    # 켤 때 잠깐 없는 건 정상
            if stale:
                self.event('⚠️', f'팔 상태가 {self.arm_timeout:.0f}초 끊김 → 바퀴 잠금 (arm_bridge 확인)')
            self.last_stale = stale
        for name, on in (('stop_lock', self.stop), ('arm_moving', moving), ('arm_lock', busy)):
            self.pub_lock[name].publish(Bool(data=on))
            self.mux.set_lock(name, on, now)

        active, reason, blocked = self.mux.select(now)
        if self.brake.step(now, active, blocked):
            self.pub_brake.publish(Twist())

        report = f'{active or "-"} {reason}'.strip()
        self.pub_active.publish(String(data=report))
        if report != self.last_report:
            self.get_logger().info(f'통과: {report}')
            self.last_report = report
            b = blocked_text(reason, self.moving)
            if b and b != self.last_blocked:
                self.event('🚧', b)
            self.last_blocked = b
        self.check_output(now)

    def check_output(self, now):
        """/cmd_vel 을 보내는 게 twist_mux 하나뿐인지 (5초 뒤부터, 바뀔 때만 알림)."""
        if now - self.t0 < 5.0:
            return
        n = self.count_publishers('/cmd_vel')
        if n == self.out_warned:
            return
        if n == 0:
            self.event('⚠️', '/cmd_vel 보내는 노드 없음: twist_mux 가 안 떴음 (sudo apt install ros-jazzy-twist-mux)')
        elif n > 1:
            self.event('⚠️', f'/cmd_vel 보내는 노드 {n}개: 잠금 우회 가능 (ros2 topic info /cmd_vel -v)')
        self.out_warned = n

    def destroy_node(self):
        try:
            self.pub_brake.publish(Twist())
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = WheelGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
