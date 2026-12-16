"""새 give_setup: 키 → 방향, 저장 검사."""
import pytest

from mobile_robot_calibration import give_setup as gs


def test_key_dir_hold_and_release():
    assert gs.key_dir('w', 10.0, 10.3) == gs.UP              # 누르고 있음 → 위
    assert gs.key_dir('x', 10.0, 10.3) == -gs.UP
    assert gs.key_dir('w', 10.0, 10.0 + gs.HOLD_SEC + 0.01) == 0   # 뗌 → 멈춤
    assert gs.key_dir(None, 10.0, 10.1) == 0
    assert gs.key_dir('w', 10.0, 10.1, up=+1) == 1           # r 로 뒤집으면 반대


def Q(e):
    return {'shoulder_pan': 97.0, 'shoulder_lift': -11.1, 'elbow_flex': e, 'wrist_flex': 21.1, 'wrist_roll': 0.5}


def test_save_limits_keeps_other_paths():
    d = {'give': [{'q': Q(-22.4)}], 'release': [], 'cycle': [1]}
    d2 = gs.save_limits(d, Q(-35), Q(-5))
    assert [p['q']['elbow_flex'] for p in d2['give_limits']] == [-35, -5]
    assert d2['give_limits'][0]['q']['gripper'] == 47.0
    assert d2['cycle'] == [1] and 'give_limits' not in d                # 다른 경로는 그대로, 원본은 안 바뀜


def test_save_limits_rejects_no_motion():
    with pytest.raises(ValueError, match='팔 높이'):
        gs.save_limits({}, Q(-35), Q(-34))


def test_status_line_short():
    assert len(gs.status_line(-28.44, -1, -1, 312.2)) < 40
    assert '-' in gs.status_line(float('nan'), 0, -1, None)


def test_korean_input_mode_keys_work():
    assert [gs.normalize_key(c) for c in 'ㅈㅌㄱㅂWx\n'] == ['w', 'x', 'r', 'q', 'w', 'x', '\n']


# ---------- 팔 노드(한 칸씩) 모드 (12-14) ----------
def L(e, w):
    return {'q': {'shoulder_pan': 97.0, 'shoulder_lift': -10.87, 'elbow_flex': e, 'wrist_flex': w,
                  'wrist_roll': 0.51, 'gripper': 47.0}, 'slow': True}


D_LIM = {'give': [{'q': Q(-22.44)}], 'release': [], 'give_limits': [L(-28.28, 26.96), L(33.44, -34.76)]}


def test_f_of_and_next_f_stay_inside_first_limits():
    top, bot = gs.outer_limits(D_LIM)
    assert gs.f_of(Q(-28.28), top, bot) == 0.0 and gs.f_of(Q(33.44), top, bot) == 1.0
    assert gs.f_of(Q(-40), top, bot) == 0.0 and gs.f_of(Q(50), top, bot) == 1.0     # 바깥은 끝으로
    assert abs(gs.f_of(Q(-22.44), top, bot) - 0.0946) < 1e-3                        # 지금 건넴 자세 ≈ 10%
    assert gs.next_f(0.1, 'w') == 0.05 and gs.next_f(0.1, 'x') == 0.15
    assert gs.next_f(0.0, 'w') is None and gs.next_f(1.0, 'x') is None             # 처음 끝 바깥으로 안 감
    assert gs.next_f(0.02, 'w') == 0.0


def test_save_step_limits_keeps_outer_and_narrows():
    d2 = gs.save_step_limits(D_LIM, 0.25, 1.0)
    assert d2['give_limits_outer'] == D_LIM['give_limits']                          # 처음 한계는 따로 남음
    assert d2['give_limits'][0]['q']['elbow_flex'] == -12.85                         # 25% = 예전 sweep 2번 자세
    assert d2['give_limits'][0]['q']['wrist_flex'] == 11.53
    assert d2['give_limits'][1]['q']['elbow_flex'] == 33.44
    assert 'give_limits_outer' not in D_LIM                                         # 원본은 안 바뀜
    d3 = gs.save_step_limits(d2, 0.1, 0.9)                                          # 다시 해도 선은 처음 한계 기준
    assert d3['give_limits_outer'] == D_LIM['give_limits']
    assert abs(d3['give_limits'][0]['q']['elbow_flex'] - (-28.28 + 0.1 * 61.72)) < 0.01


def test_save_step_limits_rejects_too_close():
    with pytest.raises(ValueError, match='두 칸'):
        gs.save_step_limits(D_LIM, 0.5, 0.55)
