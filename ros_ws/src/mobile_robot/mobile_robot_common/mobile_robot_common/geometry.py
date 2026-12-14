"""카메라 방향 + 라이다 점 → 사람 위치. ROS와 무관한 순수 계산.

'건넴 거리 D' = base_link 원점에서 사람(다리) 까지 거리 (person_distance). 보정(give_sweep), 다가가기(approach_node),
가져와줘(mission_node) 가 모두 이 함수 하나로 잰다 → 같은 D 를 비교할 수 있다.
"""
import json
import math
import os

import numpy as np


def scan_to_points(ranges, angle_min, angle_inc, range_min, range_max, tf_xyyaw):
    """LaserScan → base_link 기준 (N,2) 점. tf_xyyaw = 라이다의 base_link 기준 (x, y, yaw)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    r, a = r[ok], a[ok]
    tx, ty, yaw = tf_xyyaw
    a = a + yaw
    return np.stack([tx + r * np.cos(a), ty + r * np.sin(a)], axis=1)


def find_person(points, cam_xy, ray_angle, tol=math.radians(6), max_dist=4.0, depth=0.3):
    """카메라에서 ray_angle 방향(± tol)에 있는 가장 가까운 물체(다리)의 위치.

    points: base_link 기준 (N,2). 반환: (x, y) 또는 None
    """
    if len(points) == 0:
        return None
    d = points - np.asarray(cam_xy)
    ang = np.arctan2(d[:, 1], d[:, 0])
    diff = np.abs((ang - ray_angle + math.pi) % (2 * math.pi) - math.pi)
    dist = np.hypot(d[:, 0], d[:, 1])
    sel = (diff < tol) & (dist < max_dist)
    if not np.any(sel):
        return None
    cand, cd = points[sel], dist[sel]
    near = cd < cd.min() + depth          # 가장 가까운 덩어리만 (뒤쪽 벽 제외)
    x, y = np.median(cand[near], axis=0)
    return float(x), float(y)


def front_clearance(points, half_width=0.30, front_x=0.35, exclude=None, exclude_r=0.35):
    """로봇 앞쪽 통로(폭 2*half_width)에서 가장 가까운 점까지의 x 거리. 앞에 아무것도 없으면 inf.
    exclude=(x, y): 그 둘레 exclude_r 안의 점은 뺀다 (다가가는 대상 사람을 장애물로 세지 않기 위해)."""
    if len(points) == 0:
        return math.inf
    m = (points[:, 0] > front_x) & (np.abs(points[:, 1]) < half_width)
    if exclude is not None:
        m &= np.hypot(points[:, 0] - exclude[0], points[:, 1] - exclude[1]) > exclude_r
    return float(points[m, 0].min() - front_x) if np.any(m) else math.inf


# ---------- 건넴 거리 D (세 모듈 공용) ----------
CAM_X, CAM_Y = -0.25, 0.0            # 아래 카메라 위치 (base_link 기준, robot.launch 의 camera_x 와 같게)
HFOV_DEG = 70.0
HANDOVER_FILE = os.path.expanduser('~/give_grid.json')
D_MIN, D_MAX = 0.45, 1.5             # 이 밖의 D 는 잘못 잰 것으로 보고 안 씀


def bearing_from_u(u, img_w, hfov_deg=HFOV_DEG):
    """화면 x → 카메라 기준 방향 [rad]. 왼쪽 +."""
    fx = (img_w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return math.atan2(img_w / 2 - u, fx)


def torso_u(person, min_conf=0.5):
    """사람 몸통 가운데 화면 x: 두 어깨 가운데 (안 보이면 박스 가운데)."""
    us = [p[0] for p in (person.get('ls'), person.get('rs')) if p and p[2] >= min_conf]
    if us:
        return sum(us) / len(us)
    b = person.get('box')
    return (b[0] + b[2]) / 2 if b else None


def person_distance(points, ray, cam_xy=(CAM_X, CAM_Y)):
    """카메라에서 ray 방향의 사람까지 base_link 원점 기준 거리 [m] (못 찾으면 None)."""
    p = find_person(points, cam_xy, ray)
    return math.hypot(*p) if p else None


def load_handover_dist(path=HANDOVER_FILE):
    """보정 파일의 건넴 거리 D (없거나 이상하면 None)."""
    try:
        with open(path) as f:
            d = json.load(f).get('dist')
    except (OSError, ValueError, AttributeError):
        return None
    return float(d) if isinstance(d, (int, float)) and D_MIN <= d <= D_MAX else None
