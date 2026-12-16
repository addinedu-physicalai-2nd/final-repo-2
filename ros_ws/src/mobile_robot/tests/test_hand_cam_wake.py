"""아래 카메라 깨우기 (12-14): 보정 도구가 녹화를 시작한 동안은 임무가 없어도 전부 인식."""

from mobile_robot_perception import wake as rh


def test_wake_start_stop_and_expiry():
    assert rh.wake_until('start sweep-20261214', 100.0, 0.0) == 100.0 + rh.WAKE_MAX_SEC
    assert rh.wake_until('stop', 120.0, 700.0) == 0.0
    assert rh.wake_until('그 밖', 120.0, 700.0) == 700.0          # 모르는 말은 그대로


def test_launch_wakes_only_hand_camera():
    import pathlib
    x = pathlib.Path(__file__).parents[1].joinpath('mobile_robot_bringup/launch/robot.launch.xml').read_text()
    hand = x[x.index('name="hand_camera_node"'):]
    hand = hand[:hand.index('</node>')]
    assert '<param name="wake_topic" value="/handover/record"/>' in hand
    assert x.count('wake_topic') == 1                              # 앞 카메라(이리 와)는 원래대로
