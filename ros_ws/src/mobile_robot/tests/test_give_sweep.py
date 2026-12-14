"""자동 훑기 보정 + 몸 기준 띠."""
import pytest

from mobile_robot_calibration import give_sweep as gw
from mobile_robot_common import handover as ho


def Q(e, wf=21.0):
    return {'shoulder_pan': 97.0, 'shoulder_lift': -11.0, 'elbow_flex': e, 'wrist_flex': wf, 'wrist_roll': 0.5}


LIM = [{'q': Q(-35, 30)}, {'q': Q(5, -10)}]


def test_monotonic_drops_flipped_points():
    pts = [(0.0, 60), (0.25, 150), (0.5, 140), (0.75, 260), (1.0, None)]
    assert ho.monotonic_points(pts) == [(0.0, 60), (0.25, 150), (0.75, 260)]


def test_build_result_poses_follow_fractions():
    d = {'give': [{'q': Q(-22)}], 'cycle': [1]}
    pts = [(0.0, 60), (0.25, 150), (0.5, 140), (0.75, 260), (1.0, 380)]
    d2, c = gw.build_result(d, LIM, pts, 640, 480, 330, 170)
    assert [p['f'] for p in c['points']] == [0.0, 0.25, 0.75, 1.0] and c['dropped'] == [0.5]
    assert [p['i'] for p in c['points']] == [1, 2, 3, 4]
    g = [w['q'] for w in d2['give_grid']]
    assert g[0]['elbow_flex'] == -35 and g[2]['elbow_flex'] == -5 and g[3]['wrist_flex'] == -10
    assert d2['cycle'] == [1] and 'give_grid' not in d
    # 실행 쪽과 짝이 맞음: 손 y 205 = 150(-25)·260(-5) 사이 가운데 → -15
    pairs = ho.grid_by_v(c, d2['give_grid'] and [w['q'] for w in d2['give_grid']])
    assert ho.blend_height(205, pairs)['elbow_flex'] == pytest.approx(-15)


@pytest.mark.parametrize('pts,why', [
    ([(0.0, 60), (0.5, 120), (1.0, None)], '점이'),
    ([(0.0, 100), (0.5, 120), (1.0, 140)], '범위'),
])
def test_build_result_rejects(pts, why):
    with pytest.raises(ValueError, match=why):
        gw.build_result({}, LIM, pts, 640, 480, 320, None)


def body(wv, hip_c=0.9):
    k = lambda v, c=0.9: [300, v, c]
    return {'id': 1, 'box': [100, 0, 500, 480], 'ls': k(150), 'rs': k(150), 'lh': k(350, hip_c), 'rh': k(350, hip_c),
            'le': k(250), 're': k(250), 'lw': k(wv), 'rw': [0, 0, 0.1]}


def test_body_band_clamps_in_body_units():
    assert ho.body_band(body(250), 250) == (250, 0.5)                    # 어깨~엉덩이 가운데 → 그대로
    v, r = ho.body_band(body(-100), -100)                                # 어깨보다 훨씬 위 → 어깨 위 0.5 몸통까지만
    assert r < ho.BAND_LO and v == pytest.approx(150 + ho.BAND_LO * 200)
    v, r = ho.body_band(body(420), 420)                                  # 엉덩이 아래 → 엉덩이까지만
    assert v == 350 and r > 1
    assert ho.body_band(body(420, hip_c=0.2), 420) == (420, None)        # 엉덩이가 안 보이면 띠 없이


def test_offered_hand_gives_raw_and_banded():
    h = ho.offered_hand({'people': [body(420)]}, (300, 300))
    assert h['v_raw'] == 420 and h['v'] == 350 and h['side'] == 'l'


def test_touched_side_ignores_resting_hand():
    v0 = {'l': 400, 'r': 420}
    assert gw.touched_side({'l': (300, 402), 'r': None}, v0) is None        # 내려놓은 손이 가만있음 → 아님
    assert gw.touched_side({'l': (300, 402), 'r': (350, 150)}, v0) == 'r'   # 올라와서 멈춘 손
    assert gw.touched_side({'l': (300, 120), 'r': None}, {'l': None, 'r': None}) == 'l'   # 안 보이던 손이 나타남


def test_build_result_saves_handover_distance():
    d = {'give': [{'q': LIM[0]['q']}]}
    pts = [(0.0, 70.0), (0.25, 120.0), (0.5, 145.0), (0.75, 180.0)]
    _, c = gw.build_result(d, LIM, pts, 640, 480, 330, 170, dist=0.7234)
    assert c['dist'] == 0.723
    _, c2 = gw.build_result(d, LIM, pts, 640, 480, 330, 170)
    assert 'dist' not in c2
