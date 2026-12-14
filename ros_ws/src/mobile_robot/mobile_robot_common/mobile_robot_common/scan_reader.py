"""라이다 최신 한 장 → base_link 기준 점. approach_node 밖(mission_node, give_sweep)에서도 같은 방식으로 읽으려고 따로 둠."""
import math
import time

from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .geometry import scan_to_points


class ScanReader:
    def __init__(self, node, topic='/scan_filtered', base_frame='base_link', fresh=0.5):
        self.node, self.base_frame, self.fresh = node, base_frame, fresh
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, node)
        self.tf = None
        self.msg, self.t = None, 0.0
        node.create_subscription(LaserScan, topic, self.on_scan, qos_profile_sensor_data)

    def on_scan(self, m):
        if self.tf is None:
            try:
                t = self.buf.lookup_transform(self.base_frame, m.header.frame_id, Time(),
                                              timeout=Duration(seconds=0.1))
            except Exception:
                return
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.tf = (t.transform.translation.x, t.transform.translation.y, yaw)
        self.msg, self.t = m, time.time()

    def points(self):
        """최근 fresh 초 안의 한 장 (N,2), 없으면 None."""
        m = self.msg
        if m is None or self.tf is None or time.time() - self.t > self.fresh:
            return None
        return scan_to_points(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, self.tf)
