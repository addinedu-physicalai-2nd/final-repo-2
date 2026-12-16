"""카메라 최신 한 장 보관: 밀린 장은 버리고, 인식은 늘 가장 새 장을 받는다."""
import threading
import time

from mobile_robot_perception.camera import LatestFrame


def test_keeps_only_newest_and_counts_dropped():
    b = LatestFrame()
    for i in range(5):
        b.put(f'f{i}', float(i))
    frame, stamp, _ = b.get(timeout=0.1)
    assert frame == 'f4' and stamp == 4.0 and b.dropped == 4
    assert b.get(timeout=0.05) is None            # 새 장이 없으면 기다리다 None


def test_get_wakes_up_when_new_frame_arrives():
    b = LatestFrame()
    threading.Timer(0.05, lambda: b.put('x', 1.0)).start()
    t = time.time()
    assert b.get(timeout=1.0)[0] == 'x' and time.time() - t < 0.5
