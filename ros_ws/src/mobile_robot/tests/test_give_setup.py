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
