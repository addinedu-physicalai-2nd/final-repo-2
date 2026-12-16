"""아래 카메라 깨우기 계산 (ROS 없음, 시험용으로 노드에서 뗌)."""


WAKE_MAX_SEC = 600.0    # 깨우기 신호가 'stop' 없이 끊겨도(도구가 죽음) 이만큼 뒤엔 다시 쉼


def wake_until(data, now, cur):
    """깨우기 토픽(/handover/record: "start <이름>" / "stop") → 전부 인식을 유지할 시각 (12-14).
    보정 도구(give_sweep·give_setup·reach_measure·pull_probe)는 임무가 아니라(/mission/state IDLE) 초당 1장만 인식 →
    '0.3초 안의 손'·'1초 가만히'를 못 채워 손을 하나도 못 잼. 녹화를 시작한 동안은 전부 인식."""
    if data.startswith('start'):
        return now + WAKE_MAX_SEC
    if data.startswith('stop'):
        return 0.0
    return cur
