"""녹화 노드의 그림·한 줄 (ROS 없이)."""
import numpy as np

from mobile_robot_tools import handover_recorder as hr


def person(area_scale=1.0):
    k = lambda u, v, c=0.9: [u, v, c]
    return {'id': 1, 'box': [100, 50, 100 + 200 * area_scale, 450], 'ls': k(150, 150), 'rs': k(260, 150),
            'le': k(140, 250), 're': k(270, 250), 'lw': k(150, 330), 'rw': k(300, 320)}


def test_csv_row_columns_and_values():
    w = {'people': [person(0.2), person(1.0)]}
    dbg = {'side': 'r', 'raw_v': 320, 'gated': 320, 'filt': 318.5, 'arm': -25.1}
    w['t'] = 9.94
    row = hr.csv_row(10.0, w, 9.95, dbg, 9.9, 'tracking', 9.90)
    assert len(row) == len(hr.HEADER)
    d = dict(zip(hr.HEADER, row))
    assert d['n_people'] == 2 and d['rw_v'] == 320 and d['dbg_side'] == 'r' and d['dbg_filt'] == 318.5
    assert d['img_stamp'] == '9.900' and d['wr_t'] == '9.940'
    assert d['wrists_age'] == '0.050' and d['arm_state'] == 'tracking' and d['dbg_lost'] == ''


def test_csv_row_without_data():
    row = hr.csv_row(1.0, None, 0, None, 0, '')
    assert len(row) == len(hr.HEADER)


def test_draw_does_not_crash_and_marks_chosen_wrist():
    img = np.zeros((480, 640, 3), np.uint8)
    out = hr.draw(img, {'people': [person()]}, {'side': 'r', 'filt': 320.0}, 'tracking')
    assert out.shape == img.shape and out[320, 310].any()       # 고른 오른손목 둘레에 빨강 원
    hr.draw(img, None, None, '')
