"""터미널에는 사람이 알아야 할 사건만 한 줄씩 (2026-12-01).

(12-19) 마이크는 메인 서버(5090)에만 있음 → 마이크 점검 없음
받기  /robot/event  std_msgs/String JSON {"icon": "🦾", "text": "...", "src": "mission"}   ← 각 노드가 중요한 일만 보냄
      /rosout       rcl_interfaces/Log                                                   ← 경고(⚠️)·오류(❌)는 항상
나머지(1초마다 값, 상태 변화, 바퀴 명령 등)는 노드별 로그 파일(~/.ros/log/latest)에만 남는다.

준비 점검 (2026-12-02): 켤 때 각 부분이 '실제로 신호를 보내는지'를 토픽으로 보고 한 줄씩 ✅.
  팔(/arm/state), 앞 카메라(/person/target), 손 카메라(/person/wrists), 빅핑키 바퀴(/odom), 라이다(/scan_filtered), 다가가기(/follow/state)
  다 되면 '🤖 준비 완료', 30초 지나도 안 된 게 있으면 무엇이 안 됐고 무엇을 확인할지 한 줄.
  준비된 뒤 바퀴·라이다·카메라 신호가 3초 넘게 끊기면 한 줄, 돌아오면 한 줄.
  (각 노드가 켜자마자 보내는 '준비' 한 줄은 콘솔이 늦게 켜지면 놓쳐서 이 방식으로 바꿈)
같은 줄이 5초 안에 또 오면 한 번만 찍는다.
"""
import json
import time

import rclpy
from rcl_interfaces.msg import Log
from rclpy.node import Node
from std_msgs.msg import String

DEDUP_SEC = 5.0
READY_WAIT = 60.0   # 12-20: 다 켜질 때까지 조용히 기다렸다 한 번만 알림
LOST_SEC = 3.0
# 이름: (✅ 글, 안 될 때 확인할 것, 끊김을 볼지)
ITEMS = {
    'arm': ('팔 연결', '팔 USB·12V 전원', False),
    'front_camera': ('앞 카메라(노트북)·손 든 사람 인식', '노트북 카메라 (켤 때 로그의 "찾은 카메라" 목록)', True),
    'camera': ('손 카메라(아래)·사람 인식', 'Lenovo 카메라 USB (켤 때 로그의 "찾은 카메라" 목록)', True),
    'odom': ('빅핑키 바퀴', '빅핑키 bringup (ssh vic1)', True),
    'scan': ('라이다', '빅핑키 bringup (ssh vic1)', True),
    'follow': ('다가가기', 'robot 을 follow:=true 로', False),
}


class Readiness:
    """켤 때 준비 점검 + 끊김 감지. ROS 없음 (테스트 가능). tick() 이 찍을 줄 [(icon, text)] 을 돌려줌."""

    def __init__(self, expect, t0):
        self.expect = [e for e in ITEMS if e in expect]
        self.t0, self.last, self.extra = t0, {}, {}
        self.ready_said = self.missing_said = False
        self.lost = set()

    def seen(self, name, now, extra=''):
        """켜는 동안은 조용히 모으기만 (12-20: 늦게 켜지는 노드를 '안 됨' 으로 잘못 알리던 것). 끊겼다 돌아올 때만 알림."""
        out = []
        if name not in self.expect:
            return out
        if name in self.extra or extra:
            self.extra[name] = extra or self.extra.get(name, '')
        if name in self.lost:
            self.lost.discard(name)
            out.append(('✅', f'{ITEMS[name][0]} 신호 돌아옴'))
        self.last[name] = now
        return out

    def tick(self, now):
        out = []
        missing = [e for e in self.expect if e not in self.last]
        if not missing and not self.ready_said:
            self.ready_said = True
            names = ', '.join(ITEMS[e][0] for e in self.expect)
            out.append(('🤖', '준비 완료' + (f' ({names})' if names else '') + ' — "핑키야" 하고 불러 주세요'))
        elif missing and not self.missing_said and not self.ready_said and now - self.t0 > READY_WAIT:
            self.missing_said = True
            hints = sorted({ITEMS[e][1] for e in missing})
            out.append(('⚠️', f'{READY_WAIT:.0f}초 지나도 안 켜짐: ' + ', '.join(ITEMS[e][0] for e in missing) + ' → 확인: ' + ', '.join(hints)))
        if not (self.ready_said or self.missing_said):
            return out   # 다 켜지기 전엔 끊김도 안 봄
        for e, t in self.last.items():
            if ITEMS[e][2] and e not in self.lost and now - t > LOST_SEC:
                self.lost.add(e)
                out.append(('⚠️', f'{ITEMS[e][0]} 신호 끊김 ({LOST_SEC:.0f}초 넘게) → 확인: {ITEMS[e][1]}'))
        return out


# 켤 때마다 나오지만 동작엔 문제없는 경고 (12-20: 화면에서 뺌, ~/.ros/log 엔 남음)
BENIGN = ('framerate:', 'requesting incompatible QoS', 'Failed to transform initial pose',
          'No planners specified', 'No goal checker was specified', 'No progress checker was specified',
          'indexed_8bit_image', 'This warning will appear once')


QUIET_NODES = {'event_console'}


def event_line(t, icon, text):
    return f'{time.strftime("%H:%M:%S", time.localtime(t))}  {icon} {text}'


def parse_event(data):
    """/robot/event 한 개 → (icon, text). JSON 이 아니면 글자 그대로 (테스트 가능)."""
    try:
        d = json.loads(data)
        return d.get('icon', '•'), d.get('text', '')
    except (ValueError, AttributeError):
        return '•', data


def rosout_line(level, name, msg):
    """경고 이상만 (icon, text). 아니면 None."""
    if 'previous async trigger is still in progress' in msg:   # 팔 통신 한 주기(10ms)를 건너뜀: 한두 번은 정상 (12-09 아침에도 2번, D47)
        return 'ℹ️', '팔 통신이 한 번 늦음 — 한두 번은 정상, 팔은 그대로. 전원 뽑지 말고, 팔이 멈추거나 오류가 뜨면 "멈춰"'
    if level < Log.ERROR and any(b in msg for b in BENIGN):
        return None
    if level >= Log.ERROR:
        return '❌', f'[{name}] {msg}'
    if level >= Log.WARN:
        return '⚠️', f'[{name}] {msg}'
    return None


class Dedup:
    def __init__(self, sec=DEDUP_SEC):
        self.sec, self.seen = sec, {}

    def ok(self, key, now):
        last = self.seen.get(key)
        self.seen[key] = now
        return last is None or now - last > self.sec


class EventConsole(Node):
    def __init__(self):
        super().__init__('event_console')
        self.dedup = Dedup()
        self.create_subscription(String, '/robot/event', self.on_event, 50)
        self.create_subscription(Log, '/rosout', self.on_rosout, 100)
        expect = [n for n in ITEMS if self.declare_parameter('expect_' + n, True).value]
        self.ready = Readiness(expect, time.time())
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        self.create_subscription(String, '/arm/state', self.on_arm, 10)
        self.create_subscription(String, '/person/wrists', lambda m: self.mark('camera'), 10)
        from mobile_robot_interfaces.msg import PersonTarget
        self.create_subscription(PersonTarget, '/person/target', lambda m: self.mark('front_camera'), 10)
        self.create_subscription(Odometry, '/odom', lambda m: self.mark('odom'), 10)
        self.create_subscription(LaserScan, '/scan_filtered', lambda m: self.mark('scan'), qos_profile_sensor_data)
        self.create_subscription(String, '/follow/state', lambda m: self.mark('follow'), 10)
        self.create_timer(1.0, lambda: [self.show(*x) for x in self.ready.tick(time.time())])
        self.show('🤖', '공구봇 켜는 중… (자세한 로그: ~/.ros/log/latest, 숫자 기록: ~/robot_logs/오늘날짜/)')

    def mark(self, name, extra=''):
        for x in self.ready.seen(name, time.time(), extra):
            self.show(*x)

    def on_arm(self, m):
        if m.data != 'offline':
            self.mark('arm', m.data)

    def show(self, icon, text):
        now = time.time()
        if self.dedup.ok((icon, text), now):
            print(event_line(now, icon, text), flush=True)

    def on_event(self, m):
        icon, text = parse_event(m.data)
        self.show(icon, text)

    def on_rosout(self, m):
        if m.name in QUIET_NODES:
            return
        r = rosout_line(m.level, m.name, m.msg.split('\n')[0])
        if r:
            self.show(*r)


def main():
    rclpy.init()
    node = EventConsole()
    try:
        rclpy.spin(node)
    except BaseException:                            # Ctrl+C 등: 조용히 끝
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
