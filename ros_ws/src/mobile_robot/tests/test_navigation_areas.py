"""go_area 자리가 팀 맵의 빈 곳이고, 로봇 몸이 벽에서 떨어져 있는지 (D125)."""
import math
import os
import re
import numpy as np
import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')
HALF_L, HALF_W = 0.35, 0.30          # nav2_params_vic1.yaml footprint (70×60 cm)
MARGIN = 0.20                        # 몸 테두리 ~ 막힌 칸


def _map():
    m = yaml.safe_load(open(os.path.join(PKG, 'maps', 'finalproject_map.yaml')))
    d = open(os.path.join(PKG, 'maps', m['image']), 'rb').read()
    g = re.match(rb'P5\s+(?:#.*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', d)
    w, h, _ = map(int, g.groups())
    img = np.frombuffer(d[g.end():], np.uint8)[:w * h].reshape(h, w)
    return m, img


def _occ_xy(m, img):
    r, (ox, oy, _) = m['resolution'], m['origin']
    occ = np.argwhere(img == 0)
    h = img.shape[0]
    return ox + (occ[:, 1] + 0.5) * r, oy + (h - 1 - occ[:, 0] + 0.5) * r, r


def _body_clearance(OX, OY, r, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = OX - x, OY - y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    qx, qy = np.abs(lx) - HALF_L, np.abs(ly) - HALF_W
    d = np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0)
    return float(d.min()) - r / 2


def _areas():
    return yaml.safe_load(open(os.path.join(PKG, 'config', 'areas.yaml')))['nodes']


def test_area_names():
    a = _areas()
    for k in ('assembly', 'home', 'workspace', 'openarm'):
        assert 'yaw' in a[k], k
    for k in ('node5', 'node6'):
        assert 'yaw' not in a[k], k


def test_all_on_free_cells_and_clear():
    m, img = _map()
    OX, OY, r = _occ_xy(m, img)
    ox, oy, _ = m['origin']
    for k, v in _areas().items():
        col, row = int((v['x'] - ox) / r), img.shape[0] - 1 - int((v['y'] - oy) / r)
        assert img[row, col] == 254, (k, 'free 칸 아님')
        if 'yaw' in v:
            assert _body_clearance(OX, OY, r, v['x'], v['y'], v['yaw']) >= MARGIN, k
        else:  # 경유점: 어느 방향으로 지나가도 (가운데 ~ 모서리 0.46 m)
            assert float(np.hypot(OX - v['x'], OY - v['y']).min()) - r / 2 >= math.hypot(HALF_L, HALF_W), k


def test_main_service_area_names():
    # main_service(feat/main-service) 의 go_area area 값: assembly · openarm · workspace (12-16 오픈암 자리 하나로)
    a = _areas()
    assert {'assembly', 'openarm', 'workspace'} <= set(a)
    assert not {'openarm_l', 'openarm_r'} & set(a)


def test_clearance_check_catches_team_raw_openarm_r():
    # 팀원 원래 값은 테두리가 벽에 걸림 → 이 시험이 잡아야 함
    m, img = _map()
    OX, OY, r = _occ_xy(m, img)
    assert _body_clearance(OX, OY, r, 0.181, -0.184, 1.946) < 0.0
