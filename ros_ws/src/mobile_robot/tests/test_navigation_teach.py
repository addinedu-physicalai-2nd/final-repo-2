"""teach_core (오픈암 가르치기 판단, ros-repo-2 follow_walls 방식)"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation'))
from mobile_robot_navigation import teach_core as tc  # noqa: E402


def corridor(half=0.70, tilt_deg=0.0, rear=None):
    """로봇 기준 양옆 벽 (폭 ±half), 벽이 tilt 만큼 돌아감. rear = 뒤 벽 x"""
    s = np.linspace(-1.0, 1.0, 200)
    t = math.radians(tilt_deg)
    pts = []
    for y0 in (half, -half):
        pts += [(x * math.cos(t) - y0 * math.sin(t), x * math.sin(t) + y0 * math.cos(t)) for x in s]
    if rear is not None:
        pts += [(rear, y) for y in np.linspace(-0.5, 0.5, 50)]
    return np.array(pts)


def test_side_lines_distance_and_tilt():
    out = tc.side_lines(corridor(0.70, 3.0))
    assert set(out) == {'left', 'right'}
    for d, a, n, e in out.values():
        assert abs(d - 0.70) < 0.01 and abs(math.degrees(a) - 3.0) < 0.2 and e < 0.001
    assert abs(math.degrees(tc.wall_heading(out)) - 3.0) < 0.2


def test_wall_heading_uses_straighter_wall_when_walls_disagree():
    """12-16 실제: 왼 8.4° (흩어짐 3.1 mm) · 오른 3.8° (7.7 mm) → 예전엔 '벽 안 보임' 으로 버림 → 이제 왼쪽 하나"""
    lines = {'left': (0.70, math.radians(8.4), 73, 0.0031), 'right': (0.67, math.radians(3.8), 98, 0.0077)}
    assert abs(math.degrees(tc.wall_heading(lines)) - 8.4) < 1e-6
    lines = {'left': (0.70, math.radians(1.0), 73, 0.003), 'right': (0.67, math.radians(2.0), 98, 0.004)}
    assert abs(math.degrees(tc.wall_heading(lines)) - 1.5) < 1e-6
    assert tc.wall_heading({}) is None


def test_gaps():
    p = corridor(0.70, 0.0, rear=-0.80)
    assert abs(tc.rear_gap(p) - 0.45) < 1e-6          # 뒤 벽 0.80 - 몸 0.35
    assert abs(tc.side_gap(p) - 0.40) < 0.01          # 벽 0.70 - 몸 0.30
    assert tc.turn_gap(p) > 0.2                       # 0.70 - 0.46
    assert tc.turn_gap(corridor(0.40)) < 0            # 좁으면 돌면 닿음


def test_lane_cmd_backs_and_steers_back_to_line():
    v, w = tc.lane_cmd(U=0.3, V=0.0, h_c=0.0, yaw=0.0, goal=1.0, v_prev=0.05, v_max=0.05, dt=1 / 15)
    assert v < 0 and abs(w) < 1e-9
    # 진행 방향(뒤) 왼쪽으로 2 cm 벗어남 → 앞을 시계 방향으로 (w < 0) 틀어야 오른쪽으로 돌아옴
    _, w = tc.lane_cmd(U=0.3, V=0.02, h_c=0.0, yaw=0.0, goal=1.0, v_prev=0.05, v_max=0.05, dt=1 / 15)
    assert w < 0
    v, _ = tc.lane_cmd(U=0.0, V=0.0, h_c=0.0, yaw=0.0, goal=1.0, v_prev=0.0, v_max=0.05, dt=1 / 15)
    assert -v <= 0.25 / 15 + 1e-9                    # 출발 가속 제한
    v, _ = tc.lane_cmd(U=0.995, V=0.0, h_c=0.0, yaw=0.0, goal=1.0, v_prev=0.05, v_max=0.05, dt=1 / 15)
    assert -v < 0.03                                  # 끝에서 감속


def test_lane_sim_converges():
    """시뮬: 옆 3 cm·방향 2° 틀어진 채 뒤로 1 m → 줄로 돌아옴"""
    x, y, th = 0.0, -0.03, math.radians(2.0)          # 진행 방향(-x) 기준 V = -y... 출발선: x 축, 후진 = -x
    vp = 0.0
    for _ in range(15 * 40):
        U = -x
        V = -y                                        # 진행 방향 (-x) 왼쪽 = -y
        if U >= 1.0 - 0.005:
            break
        v, w = tc.lane_cmd(U, V, 0.0, th, 1.0, vp, 0.05, 1 / 15)
        vp = -v
        x += v * math.cos(th) / 15
        y += v * math.sin(th) / 15
        th += w / 15
    assert -x > 0.99 and abs(y) < 0.01 and abs(math.degrees(th)) < 2.0


def test_wall_end_and_exit_extra():
    """칸 입구(벽 끝)가 로봇 앞 0.30 m → 몸 앞 0.35 + 5 cm 를 넘게 10 cm 더 뒤로"""
    s = np.linspace(0.30, 1.2, 100)
    pts = np.array([(x, 0.70) for x in s] + [(x, -0.67) for x in s])
    assert tc.side_lines(pts) == {}                         # 옆 창(|x|<0.30)엔 벽 없음 = 벽이 끝남
    eL, eR = tc.wall_end_x(pts, 0.70, 1), tc.wall_end_x(pts, 0.67, -1)
    assert abs(eL - 0.30) < 1e-9 and abs(eR - 0.30) < 1e-9
    assert abs(tc.exit_extra([eL, eR], 0.05) - 0.10) < 1e-9
    assert abs(tc.exit_extra([eL, eR]) - 0.17) < 1e-9          # 기본 12 cm
    assert tc.exit_extra([0.60]) == 0.0                     # 이미 충분히 나옴
    assert abs(tc.exit_extra([None]) - 0.47) < 1e-9         # 끝을 못 찾으면 몸 반 + 12 cm


def test_start_fix_recovers_offset():
    """가르친 start 에서 마커가 (2.0, 0.1, 10°) → 로봇이 옆 5 cm·뒤 20 cm·5° 틀어진 자리에서 보면 → 그 차이를 되찾음"""
    m0 = (2.0, 0.1, math.radians(10))
    # 지금 로봇 = 가르친 자세 기준 (-0.20, 0.05, 5°). 마커(세계) = 가르친 기준 m0
    rx, ry, ra = -0.20, 0.05, math.radians(5)
    c, s = math.cos(-ra), math.sin(-ra)
    dx, dy = m0[0] - rx, m0[1] - ry
    m_now = (c * dx - s * dy, s * dx + c * dy, m0[2] - ra)
    tx, ty, ta = tc.start_fix(m_now, m0)
    # 가르친 자세(0,0,0)를 지금 로봇 기준으로 = 지금 로봇 자세의 역
    cx, sx = math.cos(-ra), math.sin(-ra)
    ex, ey = cx * (-rx) - sx * (-ry), sx * (-rx) + cx * (-ry)
    assert abs(tx - ex) < 1e-9 and abs(ty - ey) < 1e-9 and abs(ta + ra) < 1e-9


def test_ceil_hit():
    x, y = tc.ceil_hit((1.0, 0.0, 1.0), (0.13, 0.0, 0.61), 3.16)
    assert abs(x - 2.68) < 1e-9 and y == 0.0
    assert tc.ceil_hit((1.0, 0.0, -0.1), (0, 0, 0.6), 3.0) is None
