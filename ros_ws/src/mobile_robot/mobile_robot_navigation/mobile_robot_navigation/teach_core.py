"""오픈암 가르치기 판단 (ROS 없음, 12-16). 사용자 예전 코드 ros-repo-2 corridor.follow_walls · side_lines 방식.
점은 모두 로봇 기준 (x 앞, y 왼쪽, m). 로봇 몸 = footprint ±0.35 × ±0.30 (nav2_params_vic1).
"""
import math

import numpy as np

HALF_L, HALF_W = 0.35, 0.30


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def side_lines(pts, along=0.30, near=0.32, far=1.0, min_pts=15, max_std=0.012):
    """양옆 벽을 직선으로 맞춤 → {'left'|'right': (거리 m, 벽 기울기 rad, 점 수, 흩어짐 m)}.
    기울기 = 벽이 로봇 앞 방향에서 몇 rad 돌아가 있나 (+ = 왼쪽으로). 점이 적거나 흩어지면 그 벽은 뺌."""
    out = {}
    if pts is None or len(pts) == 0:
        return out
    for side, sg in (('left', 1), ('right', -1)):
        m = (np.abs(pts[:, 0]) < along) & (sg * pts[:, 1] > near) & (sg * pts[:, 1] < far)
        q = pts[m]
        res = None
        for _ in range(3):
            if len(q) < 8:
                break
            A = np.stack([np.ones(len(q)), q[:, 0]], axis=1)
            (a0, b), *_ = np.linalg.lstsq(A, q[:, 1], rcond=None)
            res = q[:, 1] - (a0 + b * q[:, 0])
            keep = np.abs(res) < max(0.01, 2.5 * np.std(res))
            if keep.all():
                break
            q = q[keep]
        if res is not None and len(q) >= min_pts and float(np.std(res)) < max_std:
            out[side] = (abs(a0) / math.hypot(1, b), math.atan(b), len(q), float(np.std(res)))
    return out


def wall_heading(lines, max_diff=math.radians(2.0)):
    """벽과 평행한 방향이 로봇 방향에서 몇 rad인가. 벽이 없으면 None.
    양쪽이 max_diff 넘게 다르면 (칸이 살짝 좁아지는 모양, 12-16 오픈암 왼 8.4° · 오른 3.8°) 더 곧은 벽(흩어짐 작은 쪽) 하나만."""
    if not lines:
        return None
    vals = list(lines.values())
    if len(vals) == 2 and abs(vals[0][1] - vals[1][1]) > max_diff:
        return float(min(vals, key=lambda v: v[3])[1])
    return float(np.mean([v[1] for v in vals]))


def rear_gap(pts, margin=0.02):
    """뒤로 갈 때: 몸 뒤쪽 (몸 폭 + margin 안) 가장 가까운 점까지 남은 거리 m (없으면 inf)."""
    if pts is None or len(pts) == 0:
        return math.inf
    m = (pts[:, 0] < -HALF_L) & (np.abs(pts[:, 1]) < HALF_W + margin)
    return float(-pts[m, 0].max() - HALF_L) if m.any() else math.inf


def side_gap(pts):
    """몸 옆 (앞뒤 몸 길이 안) 가장 가까운 점까지 남은 거리 m."""
    if pts is None or len(pts) == 0:
        return math.inf
    m = np.abs(pts[:, 0]) < HALF_L
    return float(np.abs(pts[m, 1]).min() - HALF_W) if m.any() else math.inf


def turn_gap(pts):
    """제자리 회전 때 몸 모서리가 그리는 원(반지름 = 대각선 반) 밖 여유 m. 음수면 돌면 닿음."""
    if pts is None or len(pts) == 0:
        return math.inf
    return float(np.hypot(pts[:, 0], pts[:, 1]).min() - math.hypot(HALF_L, HALF_W))


def lane_cmd(U, V, h_c, yaw, goal, v_prev, v_max, dt, k_lat=3.0, steer_max=math.radians(6.0), w_max=0.25, acc=0.25):
    """뒤로 가는 줄 따라가기 (ros-repo-2 follow_walls): U = 출발선 따라 간 거리, V = 줄에서 옆 (+ = 진행 방향 왼쪽).
    h_c = 벽과 평행한 '로봇 앞' 방향. 반환 (v 음수 = 후진, w)."""
    mot = max(-steer_max, min(steer_max, -math.atan(k_lat * V)))
    h_t = wrap(h_c + mot)
    w = max(-w_max, min(w_max, 2.5 * wrap(h_t - yaw)))
    v = max(0.0, min(v_max, v_prev + acc * dt, 0.02 + 1.5 * (goal - U)))
    return -v, w * min(1.0, v / 0.03)          # 회전은 속도에 비례 (12-16 17:12 끝 2 cm 에서 +0.4° → −1.9°)


def wall_end_x(pts, d, sg, band=0.06, x_min=-0.30, x_max=1.5):
    """옆 벽(거리 d, 왼쪽 sg=+1 / 오른쪽 -1)이 앞쪽 어디서 시작하나 = 그 벽 띠 안 점의 가장 작은 x (없으면 None).
    뒤로 빠지다 옆 창(|x|<0.30)에서 벽이 사라지면 벽 끝(칸 입구)은 로봇 앞에 있음."""
    if pts is None or len(pts) == 0:
        return None
    m = (np.abs(sg * pts[:, 1] - d) < band) & (pts[:, 0] > x_min) & (pts[:, 0] < x_max)
    return float(pts[m, 0].min()) if m.any() else None


def exit_extra(ends, margin=0.12):
    """칸에서 몸이 완전히 나오려면 더 뒤로 갈 거리 m: 몸 앞(+HALF_L)이 벽 끝보다 margin(기본 12 cm, 제자리 회전 때 앞 모서리가 더 바깥을 쓸어서) 만큼 뒤에 오게.
    ends = 벽 끝 x 목록 (None 은 뺌). 끝을 못 찾으면 몸 길이 반 + margin 만큼 (모르면 넉넉히)."""
    xs = [e for e in ends if e is not None]
    if not xs:
        return HALF_L + margin
    return max(0.0, HALF_L + margin - min(xs))


def front_gap(pts, margin=0.02):
    """앞으로 갈 때: 몸 앞쪽 (몸 폭 + margin 안) 가장 가까운 점까지 남은 거리 m."""
    if pts is None or len(pts) == 0:
        return math.inf
    m = (pts[:, 0] > HALF_L) & (np.abs(pts[:, 1]) < HALF_W + margin)
    return float(pts[m, 0].min() - HALF_L) if m.any() else math.inf


def fwd_cmd(U, V, h, yaw, goal, v_prev, v_max, dt, k_lat=3.0, steer_max=math.radians(6.0), w_max=0.25, acc=0.25):
    """앞으로 줄 따라가기 (도킹 = 가르친 길 거꾸로). 회전은 속도에 비례 (서는 순간 몸이 돌지 않게, 12-16 가르치기 끝 −1.9° 원인)."""
    mot = max(-steer_max, min(steer_max, -math.atan(k_lat * V)))
    v = max(0.0, min(v_max, v_prev + acc * dt, 0.02 + 1.5 * (goal - U)))
    w = max(-w_max, min(w_max, 2.5 * wrap(wrap(h + mot) - yaw))) * min(1.0, v / 0.03)
    return v, w


def ceil_hit(d_base, c_base, z_ceil):
    """카메라(위치 c_base)에서 방향 d_base 로 쏜 빛이 천장 높이 z_ceil 과 만나는 점 (x, y). 위를 안 보면 None."""
    if d_base[2] <= 1e-6:
        return None
    t = (z_ceil - c_base[2]) / d_base[2]
    return (c_base[0] + t * d_base[0], c_base[1] + t * d_base[1])


def marker_pose(corners_xy):
    """천장 마커 네 모서리 (로봇 기준 x, y) → (가운데 x, 가운데 y, 0→1 모서리 방향 rad)"""
    c = np.asarray(corners_xy, float)
    cx, cy = c.mean(axis=0)
    e = c[1] - c[0]
    return float(cx), float(cy), math.atan2(e[1], e[0])


def start_fix(m_now, m_taught):
    """같은 마커를 지금·가르칠 때 로봇 기준으로 봄 → 가르친 start 자세가 지금 로봇 기준 어디인가 (x, y, yaw).
    T(로봇→가르친 로봇) = M_now ∘ M_taught⁻¹"""
    x, y, a = m_now
    x0, y0, a0 = m_taught
    da = wrap(a - a0)
    c, s = math.cos(da), math.sin(da)
    # 가르친 로봇 원점 = 마커 기준 -m_taught 를, 지금 마커 기준으로 옮김
    tx = x - (c * x0 - s * y0)
    ty = y - (s * x0 + c * y0)
    return tx, ty, da
