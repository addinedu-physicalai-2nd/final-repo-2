"""조립 셀 안내: /mission/event·/mission/state → 문장 → /robot/say (tts_node 가 읽음). 도메인 52 안에서만.

문장은 announce.py 의 SAY 표. 끄기: enabled:=false (또는 tts_node 를 안 켬)
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .announce import Announcer


class AnnouncerNode(Node):
    def __init__(self):
        super().__init__('announcer_node')
        self.enabled = self.declare_parameter('enabled', True).value
        self.a = Announcer()
        self.pub = self.create_publisher(String, '/robot/say', 10)
        self.create_subscription(String, '/mission/event', lambda m: self.say(self.a.on_event(m.data)), 50)
        self.create_subscription(String, '/mission/state', lambda m: self.say(self.a.on_state(m.data)), 10)
        self.get_logger().info('announcer_node: /mission/event·state → /robot/say' + ('' if self.enabled else ' (꺼짐)'))

    def say(self, lines):
        for t in lines:
            self.get_logger().info(f'안내: {t}')
            if self.enabled:
                self.pub.publish(String(data=t))


def main():
    rclpy.init()
    n = AnnouncerNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
