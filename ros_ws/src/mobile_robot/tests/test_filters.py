"""손 높이 필터: One Euro (떨림 vs 지연), 한 프레임 튐 버리기."""
import random

from mobile_robot_common import handover as ho


def test_one_euro_smooths_jitter_when_still():
    random.seed(0)
    f = ho.OneEuro()
    raw = [300 + random.uniform(-12, 12) for _ in range(60)]   # 가만있는 손, 키포인트 ±12px 떨림
    out = [f(i / 15, v) for i, v in enumerate(raw)]
    assert max(out[20:]) - min(out[20:]) < 0.4 * (max(raw[20:]) - min(raw[20:]))


def test_one_euro_follows_fast_move():
    f = ho.OneEuro()
    for i in range(15):
        f(i / 15, 300)
    out = [f(1 + i / 15, 300 + 15 * i) for i in range(1, 16)]   # 1초에 225px 빠르게 올라감
    assert out[-1] > 300 + 15 * 15 - 60                         # 많이 늦지 않음


def test_jump_gate_drops_single_spike_but_accepts_real_move():
    g = ho.JumpGate(max_jump=60, n=3)
    assert g(300) == 300
    assert g(450) is None                                       # 한 프레임 튐 → 버림
    assert g(305) == 305
    assert g(420) is None and g(422) is None                    # 진짜로 옮겨 감 → 3프레임째 받아들임
    assert g(421) == 421
