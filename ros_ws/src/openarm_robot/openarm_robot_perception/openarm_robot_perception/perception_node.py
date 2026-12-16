"""③ 기술층: 외부 top 캠 (ABKO, 학습 입력 아님). 지금은 영상만 내보냄.

/camera/openarm_top/image_raw/compressed (JPEG, publish_hz)
TODO: AMR 칸에 공구가 실렸는지 확인 (붓기 성공 판정), 왼쪽 AMR 집기 전 공구 위치 확인
노출: v4l2-ctl 로 자동 노출 유지 (수동 771 은 어두웠음)
"""
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        dev = self.declare_parameter('device', '/dev/video8').value
        w = self.declare_parameter('width', 1280).value
        h = self.declare_parameter('height', 720).value
        hz = self.declare_parameter('publish_hz', 5.0).value
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        if not self.cap.isOpened():
            self.get_logger().error(f'카메라 못 엶: {dev}')
        self.pub = self.create_publisher(CompressedImage, '/camera/openarm_top/image_raw/compressed', 1)
        self.create_timer(1.0 / hz, self.tick)

    def tick(self):
        ok, img = self.cap.read()
        if not ok:
            return
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        m = CompressedImage(format='jpeg', data=buf.tobytes())
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'openarm_top_cam'
        self.pub.publish(m)


def main():
    rclpy.init()
    n = PerceptionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.cap.release()
        n.destroy_node()
        rclpy.try_shutdown()
