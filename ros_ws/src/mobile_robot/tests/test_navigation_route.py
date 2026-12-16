"""go_area 경유점 고르기 (route_core, ROS 없음, D125).
경유점 node5·node6 = 좁은 문·U턴 앞. 경로가 그 부근을 지나가면 찍고 감 (사용자 12-16)."""
import heapq
import math
import os
import re
import sys

import numpy as np
import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')
sys.path.insert(0, PKG)
from mobile_robot_navigation import route_core as rc  # noqa: E402

VIAS = {'node5': {'x': 0.0, 'y': 5.0}, 'node6': {'x': 0.0, 'y': 1.0}}


def _line(a, b, n=50):
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def test_pick_in_path_order_both_ways():
    down = _line((0.3, 7.0), (0.3, -1.0))
    assert rc.pick_vias(down, VIAS, down[0]) == ['node5', 'node6']
    up = down[::-1]
    assert rc.pick_vias(up, VIAS, up[0]) == ['node6', 'node5']


def test_far_path_and_skip_near_start_or_goal():
    far = _line((3.0, 7.0), (3.0, -1.0))
    assert rc.pick_vias(far, VIAS, far[0]) == []                       # 1 m 밖으로 지나감
    p = _line((0.0, 5.2), (0.0, -1.0))
    assert rc.pick_vias(p, VIAS, p[0]) == ['node6']                      # node5 바로 옆에서 출발
    assert rc.pick_vias(p, VIAS, p[0], goal=(0.0, 1.3)) == []            # node6 바로 옆이 목적지
    assert rc.pick_vias([], VIAS, (0, 0)) == []


def test_through_poses_heading_and_goal_yaw():
    goal = {'x': 4.0, 'y': 1.0, 'yaw': 0.5}
    ps = rc.through_poses(['node5', 'node6'], VIAS, goal)
    assert len(ps) == 3
    assert math.isclose(ps[0][2], -math.pi / 2)                          # node5 → node6 (아래)
    assert math.isclose(ps[1][2], 0.0)                                   # node6 → 목적지 (오른쪽)
    assert ps[2] == (4.0, 1.0, 0.5)
    z, w = rc.yaw_to_quat(math.pi / 2)
    assert math.isclose(z, math.sqrt(0.5)) and math.isclose(w, math.sqrt(0.5))


# --- 팀 맵에서: Nav2 계획 대신 비슷한 격자 최단 경로(벽 가까울수록 비쌈)로 '어느 길에서 찍나' 확인 ---
def _grid():
    m = yaml.safe_load(open(os.path.join(PKG, 'maps', 'finalproject_map.yaml')))
    d = open(os.path.join(PKG, 'maps', m['image']), 'rb').read()
    g = re.match(rb'P5\s+(?:#.*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', d)
    w, h, _ = map(int, g.groups())
    img = np.frombuffer(d[g.end():], np.uint8)[:w * h].reshape(h, w)
    occ = img == 0
    near = np.zeros_like(occ)            # 0.30 m 안 = 못 감, 0.6 m 안 = 비쌈
    soft = np.zeros_like(occ)
    for dr in range(-12, 13):
        for dc in range(-12, 13):
            dd = math.hypot(dr, dc) * m['resolution']
            if dd <= 0.30 or dd <= 0.60:
                sh = np.roll(np.roll(occ, dr, 0), dc, 1)
                if dd <= 0.30:
                    near |= sh
                soft |= sh
    cost = np.where(near, np.inf, np.where(soft, 4.0, 1.0))
    return m, h, w, cost


def _plan(m, h, w, cost, a, b):
    r, (ox, oy, _) = m['resolution'], m['origin']
    cell = lambda x, y: (h - 1 - int((y - oy) / r), int((x - ox) / r))  # noqa: E731
    s, t = cell(*a), cell(*b)
    dist, prev, q = {s: 0.0}, {}, [(0.0, s)]
    while q:
        c, u = heapq.heappop(q)
        if u == t:
            break
        if c > dist[u]:
            continue
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                v = (u[0] + dr, u[1] + dc)
                if (dr or dc) and 0 <= v[0] < h and 0 <= v[1] < w and np.isfinite(cost[v]):
                    nc = c + cost[v] * math.hypot(dr, dc)
                    if nc < dist.get(v, 1e18):
                        dist[v], prev[v] = nc, u
                        heapq.heappush(q, (nc, v))
    out = [t]
    while out[-1] != s:
        out.append(prev[out[-1]])
    return [(ox + (c[1] + 0.5) * r, oy + (h - 1 - c[0] + 0.5) * r) for c in out[::-1]]


def test_team_map_routes():
    goals, vias = rc.split_areas(rc.load_areas(os.path.join(PKG, 'config', 'areas.yaml')))
    m, h, w, cost = _grid()

    def picks(a, b):
        p = _plan(m, h, w, cost, (goals[a]['x'], goals[a]['y']), (goals[b]['x'], goals[b]['y']))
        return rc.pick_vias(p, vias, p[0], goal=(goals[b]['x'], goals[b]['y']))
    assert picks('home', 'workspace') == ['node5', 'node6']        # 왼쪽 복도로 내려감 (좁은 문·U턴)
    assert picks('workspace', 'assembly') == ['node6', 'node5']    # 거꾸로도 순서대로
    assert picks('home', 'assembly') == []                         # 위쪽 방 안 — 안 찍음


def test_only_assembly_docks_for_now():
    nodes = rc.load_areas(os.path.join(PKG, 'config', 'areas.yaml'))
    assert {k: v['dock'] for k, v in nodes.items() if 'dock' in v} == {'assembly': 'assembly'}


def test_pass_radius_only_changes_remove_passed_goals():
    xml = ('<root><BehaviorTree><Sequence>'
           '<RemovePassedGoals input_goals="{goals}" output_goals="{goals}" radius="0.7"/>'
           '<RateController hz="0.333"/></Sequence></BehaviorTree></root>')
    out = rc.bt_with_pass_radius(xml, 0.3)
    assert 'radius="0.3"' in out and 'radius="0.7"' not in out
    assert out.replace('radius="0.3"', 'radius="0.7"') == xml          # 다른 곳은 그대로
    import pytest
    with pytest.raises(ValueError):
        rc.bt_with_pass_radius('<root/>', 0.3)                           # 못 찾으면 멈춤 (조용히 기본값으로 가지 않게)


def test_installed_nav2_bt_has_one_remove_passed_goals():
    p = '/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml'
    if not os.path.exists(p):
        import pytest
        pytest.skip('Nav2 없음 (노트북에서만)')
    assert 'radius="0.3"' in rc.bt_with_pass_radius(open(p).read(), 0.3)


def test_set_area_keeps_other_lines_and_dock():
    text = ('# 머리 주석\nnodes:\n'
            '  assembly:  {x: -3.616, y: 4.448, yaw: -1.185, dock: assembly}   # 예전\n'
            '  node5:     {x: -5.082, y: 0.485}\n')
    out = rc.set_area(text, 'assembly', -3.5, 4.25, -1.2, '12-16 save_area')
    lines = out.splitlines()
    assert lines[0] == '# 머리 주석' and lines[3] == '  node5:     {x: -5.082, y: 0.485}'
    assert lines[2] == '  assembly: {x: -3.500, y: 4.250, yaw: -1.200, dock: assembly}   # 12-16 save_area'
    d = yaml.safe_load(out)['nodes']
    assert d['assembly'] == {'x': -3.5, 'y': 4.25, 'yaw': -1.2, 'dock': 'assembly'}
    out2 = rc.set_area(text, 'charger', 1.0, 2.0, 0.0)               # 없던 자리는 끝에 추가
    assert yaml.safe_load(out2)['nodes']['charger'] == {'x': 1.0, 'y': 2.0, 'yaw': 0.0}


def test_mean_pose_wraps_angle():
    x, y, yaw = rc.mean_pose([(0, 0, math.pi - 0.01), (2, 2, -math.pi + 0.01)])
    assert (x, y) == (1, 1) and abs(abs(yaw) - math.pi) < 1e-9


def test_routes_yaml_points_are_free_and_final_faces_openarm_slot():
    """그린 경로(routes.yaml): 모든 점이 빈 칸, 마지막 6번은 7번 쪽(28°)을 봄"""
    import yaml as _y
    nav = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')
    r = _y.safe_load(open(os.path.join(nav, 'config', 'routes.yaml')))['openarm_survey']
    assert len(r) == 6 and abs(r[-1]['yaw'] - 0.496) < 1e-6
    import re as _re
    d = open(os.path.join(nav, 'maps', 'finalproject_map.pgm'), 'rb').read()
    m = _re.match(rb'P5\s+(?:#.*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', d)
    w, h = int(m.group(1)), int(m.group(2))
    px = d[m.end():]
    for p in r:
        c, rr = int((p['x'] + 11) / 0.05), int(h - (p['y'] + 6.94) / 0.05)
        assert px[rr * w + c] == 254, p
