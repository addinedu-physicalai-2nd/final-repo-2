"""오픈암 길 파일 만들기 시험 (파이썬, ROS 없음, 12-16 밤). 도킹 판단은 C++ (mobile_robot_navigation/test/test_openarm.cpp)."""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'mobile_robot_navigation'))

from mobile_robot_navigation import map_icp as mi  # noqa: E402
from mobile_robot_navigation import openarm_route as orr  # noqa: E402


def room():
    s = np.arange(0, 3.0, 0.01)
    t = np.arange(0, 2.0, 0.01)
    W = [np.c_[s, np.zeros_like(s)], np.c_[s, np.full_like(s, 2.0)], np.c_[np.zeros_like(t), t], np.c_[np.full_like(t, 3.0), t],
         np.c_[np.full(30, 1.5), np.linspace(0.8, 1.1, 30)]]
    return np.vstack(W)


def seen_from(P, pose):
    L = orr.apply(orr.inverse(pose), P)
    return L[np.hypot(L[:, 0], L[:, 1]) < 3.0]


def test_icp_recovers_offset():
    P = room()
    true = (1.0, 0.6, math.radians(10))
    res = mi.locate(seen_from(P, true), mi.MapRef(P), (1.04, 0.57, math.radians(12)))
    e = orr.compose(orr.inverse(true), res['pose'])
    assert res['inlier'] > 0.9 and abs(e[0]) < 0.005 and abs(e[1]) < 0.005 and abs(e[2]) < math.radians(0.2)


def test_line_meet_and_segments():
    p = orr.line_meet((0, 0), 0.0, (2, -1), math.pi / 2)
    assert abs(p[0] - 2) < 1e-9 and abs(p[1]) < 1e-9
    corr = [(0.05 * i, 0.0, 0.0) for i in range(20)] + [(1.0, -0.05 * i, -math.pi / 2) for i in range(1, 20)]
    segs = orr.segments(corr, 0.0)
    assert len(segs) == 2 and abs(segs[1][0] + math.pi / 2) < 1e-9


def test_scan_pts_self_mask():
    ang = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    r = np.full(720, 2.0)
    for deg in (-157.0, 160.0):
        i = int(np.argmin(np.abs(((np.degrees(ang + math.pi) + 180) % 360 - 180) - deg)))
        r[i] = 0.78
    p = orr.scan_pts(-math.pi, 2 * math.pi / 720, r.tolist())
    assert (np.hypot(p[:, 0], p[:, 1]) < 1.0).sum() == 0


def test_spots_and_human_route():
    # 앞으로 1 m → 제자리 90° 오른쪽 → 앞으로 1 m (최종 = 끝)
    corr = [(0.05 * i, 0.0, 0.0) for i in range(21)] + [(1.0, 0.0, -math.radians(10 * k)) for k in range(1, 10)] + \
           [(1.0, -0.05 * i, -math.pi / 2) for i in range(1, 21)]
    sp = orr.spots(corr)
    assert len(sp) == 1 and math.hypot(sp[0][2][0] - 1.0, sp[0][2][1]) < 1e-6
    legs = orr.human_route(corr, (1.0, -1.0, -math.pi / 2), say=lambda *a: None)
    assert len(legs) == 2 and legs[1]['final'] and legs[1]['fix'] and np.allclose(legs[1]['path'][-1], [1.0, -1.0])


def test_shift_for_room_moves_line_off_obstacle():
    # 세로 선 B(x=1) 아래 끝 꺾는 점 근처 오른쪽에 장애물 → 선을 옮겨 여유를 늘림
    lines = [((0.0, 0.0), 0.0), ((1.0, 0.0), -math.pi / 2), ((0.0, -1.0), 0.0)]
    static = np.array([[1.55, -1.0], [1.55, 0.0]])          # 꺾는 점에서 0.55 m
    out = orr.shift_for_room(lines, static, say=lambda *a: None)
    c = orr.corners(out, (0.0, 0.0))
    assert min(orr.turn_room(static, c[1]), orr.turn_room(static, c[2])) > orr.turn_room(static, (1.0, -1.0))


def test_write_txt_roundtrip(tmp_path):  # v2: leg 이름 관문 최종 회전 점수 + 점 줄
    R = {'start': [0, 0, 0], 'final': {'pose': [1, 0, 0], 'pts': room().tolist(), 'front_gap': 0.1},
         'legs': [{'name': 'D', 'path': [[0, 0], [0.5, 0], [1, 0]], 'gate': True, 'final': True, 'turn': True}],
         'map': room().tolist(), 'static': room().tolist()}
    f = tmp_path / 'r.txt'
    orr.write_txt(R, str(f))
    txt = f.read_text().splitlines()
    assert txt[1].startswith('start') and txt[3] == 'leg D 1 1 1 1 3' and txt[4] == '0.0000 0.0000'  # v3: 서서 맞춤 칸 추가
