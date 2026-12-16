"""건넴 거리 측정: 거리마다 '내민 팔이 얼마나 보였나' 요약."""
from mobile_robot_calibration import reach_measure as rm


def person(lw_c=0.9, le_c=0.9, top=50, bottom=470, v=300):
    k = lambda u, vv, c=0.9: [u, vv, c]
    return {'box': [100, top, 500, bottom], 'ls': k(250, 150), 'rs': k(380, 150), 'le': k(240, 260, le_c),
            're': k(390, 260, 0.2), 'lw': k(260, v, lw_c), 'rw': k(400, 460, 0.1)}


def test_summary_counts_visible_arm_and_cuts():
    frames = [person(v=300 + i % 3) for i in range(8)] + [person(lw_c=0.2), None]
    r = rm.summarize(frames)
    assert r['side'] == 'l' and r['arm_visible'] == 0.8 and r['person'] == 0.9
    assert r['wrist_v'] == 301 and r['wrist_jitter'] < 2 and r['sh_w'] == 130
    assert r['cut_top'] == 0 and r['cut_bottom'] == 0
    assert rm.good(r)


def test_summary_close_person_cut_off():
    r = rm.summarize([person(le_c=0.1, top=0, bottom=480) for _ in range(5)])
    assert r['arm_visible'] == 0 and r['cut_top'] == 1 and r['cut_bottom'] == 1 and not rm.good(r)


def test_hfov_estimate():
    # 어깨 0.40 m 가 1.0 m 에서 200 px → f = 500 px → 화각 = 2·atan(320/500) ≈ 65°
    assert round(rm.hfov_from(200, 1.0, 0.40)) == 65
