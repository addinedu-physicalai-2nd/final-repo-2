"""빅핑키 /odom → 노트북 시계로 찍은 TF (odom_local → base_local), 50 Hz (12-14 D102).

왜: 도킹 서버(Nav2 Jazzy controller)가 매 제어마다 '지금 시각(now)'의 base→odom TF 를 찾는다
(isTrajectoryCollisionFree, use_collision_detection 을 꺼도 실행, 기다리는 시간 = controller.transform_tolerance).
빅핑키 odom TF 는 와이파이로 늦게·몰려서 와서 'extrapolation into the future' → Failed to get control (12-14 실기 3번).
그래서 도킹 쪽은 빅핑키 TF 대신, 마지막으로 받은 /odom 자세를 노트북 시계로 계속 찍어 주는 별도 TF 를 쓴다.
(바퀴 쪽 TF 이름 odom·base_footprint 와 겹치지 않게 odom_local·base_local. 카메라 TF 의 부모도 base_local.)
늦음: /odom 이 와이파이로 늦은 만큼 (0.1~0.3초) 위치가 늦음 → 4 cm/s 에서 4~12 mm, 멈추면 0. /odom 이 0.5초 넘게 안 오면 TF 를 안 보냄 (멈춤).
"""
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class OdomTfRelay(Node):
    def __init__(self):
        super().__init__('odom_tf_relay')
        self.parent = self.declare_parameter('parent_frame', 'odom_local').value
        self.child = self.declare_parameter('child_frame', 'base_local').value
        self.stale = self.declare_parameter('stale_sec', 0.5).value
        self.last, self.last_t = None, 0.0
        self.br = TransformBroadcaster(self)
        # best effort (12-15 D106): reliable 은 와이파이에서 빠진 패킷을 다시 받을 때까지 뒤 메시지가 줄 서서 0.5초 넘게 끊겨 보임
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(1.0 / self.declare_parameter('rate', 50.0).value, self.tick)

    def on_odom(self, m):
        self.last, self.last_t = m, time.time()

    def tick(self):
        if self.last is None or time.time() - self.last_t > self.stale:
            return                                        # 바퀴 정보가 끊기면 TF 도 끊김 → 도킹 서버가 멈춤 (안전 쪽)
        p = self.last.pose.pose
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.parent
        t.child_frame_id = self.child
        t.transform.translation.x = p.position.x
        t.transform.translation.y = p.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation = p.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    n = OdomTfRelay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
