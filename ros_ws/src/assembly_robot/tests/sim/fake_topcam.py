"""가짜 탑캠 JPEG (HMI 확인용): 녹화 영상을 반복 재생해서 /camera/top/image_raw/compressed 로 10 Hz
사용: python3 fake_topcam.py <video.mp4>"""
import sys
import time

import cv2
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

rclpy.init()
n = rclpy.create_node('fake_topcam')
pub = n.create_publisher(CompressedImage, '/camera/top/image_raw/compressed',
                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
cap = cv2.VideoCapture(sys.argv[1])
while rclpy.ok():
    ok, f = cap.read()
    if not ok:
        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
        continue
    for _ in range(2):
        cap.read()                                   # 30 fps 영상 → 10 Hz
    ok, buf = cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, 70])
    m = CompressedImage()
    m.format = 'jpeg'
    m.data = buf.tobytes()
    pub.publish(m)
    time.sleep(0.1)
