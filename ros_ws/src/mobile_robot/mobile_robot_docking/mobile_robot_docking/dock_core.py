"""도킹 계산 (ROS 없음, 시험용). 2026-12-14 D99·D100·D101.

Nav2 opennav_docking SimpleNonChargingDock (Jazzy 소스) 이 검출 자세를 도킹 자세로 바꾸는 규칙을 그대로 따라 설정값을 만든다:
  dock 회전 = (검출 회전) × (설정 회전) 의 yaw 만,  dock 위치 = 검출 위치 + Rz(dock yaw)·(tx, ty),  z = 0
  설정 회전 = tf2::Quaternion::setEuler(pitch, roll, yaw)  (tf2/Bullet: setEuler(Y축, X축, Z축) = Ry·Rx·Rz)
가르치기: 로봇을 그 자리에 두고 잰 마커 자세(카메라 기준) + 카메라 위치(로봇 기준) → 마커의 로봇 기준 자세 M →
  설정 회전 = M⁻¹ (그러면 그 자리에서 dock 회전 = 로봇 방향), (tx, ty) = −(M 의 x, y).
쿼터니언은 (x, y, z, w). numpy 만 씀 (노트북에 scipy 없어도 됨).
"""
import math

import numpy as np


# ---------- 회전 ----------
def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def q_inv(q):
    return np.array([-q[0], -q[1], -q[2], q[3]]) / float(np.dot(q, q))


def q_axis(axis, ang):
    s = math.sin(ang / 2)
    v = {'x': (s, 0, 0), 'y': (0, s, 0), 'z': (0, 0, s)}[axis]
    return np.array([*v, math.cos(ang / 2)])


def q_rpy(roll, pitch, yaw):
    """ROS 의 roll·pitch·yaw (고정축 x→y→z) = Rz·Ry·Rx."""
    return q_mul(q_axis('z', yaw), q_mul(q_axis('y', pitch), q_axis('x', roll)))


def q_rot(q, v):
    p = np.array([v[0], v[1], v[2], 0.0])
    return q_mul(q_mul(q, p), q_inv(q))[:3]


def quat_to_rpy(q):
    """(x, y, z, w) → ROS roll·pitch·yaw."""
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def q_yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def tf2_set_euler(yaw_y, pitch_x, roll_z):
    """tf2::Quaternion::setEuler(yaw, pitch, roll) 그대로 (Bullet: yaw = Y축, pitch = X축, roll = Z축)."""
    hy, hp, hr = yaw_y / 2, pitch_x / 2, roll_z / 2
    cy, sy, cp, sp, cr, sr = math.cos(hy), math.sin(hy), math.cos(hp), math.sin(hp), math.cos(hr), math.sin(hr)
    return np.array([cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy,
                     sr * cp * cy - cr * sp * sy,
                     cr * cp * cy + sr * sp * sy])


def solve_detection_rotation(q):
    """q 와 같은 회전이 되는 Nav2 설정 (roll, pitch, yaw). Nav2 는 setEuler(pitch, roll, yaw) = Ry(pitch)·Rx(roll)·Rz(yaw)."""
    x, y, z, w = q
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    roll = math.asin(max(-1.0, min(1.0, -r[1, 2])))      # X
    pitch = math.atan2(r[0, 2], r[2, 2])                  # Y
    yaw = math.atan2(r[1, 0], r[1, 1])                    # Z
    return roll, pitch, yaw


# ---------- 카메라 ----------
def camera_quat(pitch_up_deg, upside_down=True):
    """로봇(x 앞, y 왼쪽, z 위) 기준 카메라 광학 프레임(z 앞, x 오른쪽, y 아래)의 회전. 위로 pitch_up, 거꾸로 달면 광축으로 180°."""
    # 로봇 → 몸체(앞을 보는 카메라)를 위로 든 것: y축으로 −pitch
    q_body = q_axis('y', -math.radians(pitch_up_deg))
    # 몸체 → 광학: 광학 x = −몸 y, 광학 y = −몸 z, 광학 z = 몸 x  (= rpy(−90°, 0, −90°))
    q_opt = q_rpy(-math.pi / 2, 0.0, -math.pi / 2)
    q = q_mul(q_body, q_opt)
    if upside_down:
        q = q_mul(q, q_axis('z', math.pi))
    return q


def marker_in_base(rec, cam_xyz, cam_q):
    """가르치기 기록(카메라 기준 마커: x,y,z,roll,pitch,yaw) → 로봇 기준 (위치, 쿼터니언)."""
    qm = q_rpy(rec['roll'], rec['pitch'], rec['yaw'])
    p = q_rot(cam_q, [rec['x'], rec['y'], rec['z']]) + np.asarray(cam_xyz, float)
    return p, q_mul(cam_q, qm)


def dock_params(rec, cam_xyz, cam_q):
    """그 자리를 도킹 자리로 만드는 Nav2 SimpleNonChargingDock 설정."""
    p, qmb = marker_in_base(rec, cam_xyz, cam_q)
    roll, pitch, yaw = solve_detection_rotation(q_inv(qmb))
    return {'external_detection_translation_x': float(-p[0]), 'external_detection_translation_y': float(-p[1]),
            'external_detection_rotation_roll': roll, 'external_detection_rotation_pitch': pitch,
            'external_detection_rotation_yaw': yaw}


def nav2_refined(det_p, det_q, prm):
    """Nav2 getRefinedPose 를 흉내 (고정 프레임의 검출 자세 → 도킹 (x, y, yaw)). 시험·확인용."""
    qc = tf2_set_euler(prm['external_detection_rotation_pitch'], prm['external_detection_rotation_roll'],
                       prm['external_detection_rotation_yaw'])
    yaw = q_yaw(q_mul(det_q, qc))
    tx, ty = prm['external_detection_translation_x'], prm['external_detection_translation_y']
    return (det_p[0] + math.cos(yaw) * tx - math.sin(yaw) * ty, det_p[1] + math.sin(yaw) * tx + math.cos(yaw) * ty, yaw)


def pitch_from_markers(recs, lo=10.0, hi=70.0, step=0.1):
    """바닥과 평행한 마커들의 기울기로 카메라가 위로 든 각도 찾기 (마커 법선이 로봇 기준 아래를 향하게)."""
    best = None
    for k in range(int((hi - lo) / step) + 1):
        p = lo + k * step
        cq = camera_quat(p)
        err = 0.0
        for r in recs:
            _, q = marker_in_base(r, (0, 0, 0), cq)
            n = q_rot(q, [0, 0, 1])
            err += math.degrees(math.acos(max(-1.0, min(1.0, -n[2]))))
        if best is None or err < best[1]:
            best = (p, err)
    return best


# ---------- 단계 ----------
class ForwardGate:
    """2단계 (천장 → 테이블 아래 사이): 곧게 천천히 가다가 테이블 아래 마커가 **새 사진으로 연속 n 번** 잡히면 'found',
    max_dist 를 넘으면 'too_far', 그 밖엔 'go'.
    12-14 실기: 확인 주기(1/15초)마다 새 사진이 아직 안 온 것까지 '놓침'으로 쳐서 0 으로 되돌림 → 사진 간격 0.035~0.070초로
    들쭉날쭉해 5번을 못 채우고 61 cm 끝까지 감. → 새 사진이 왔을 때만 세고, 마지막 검출이 gap 초 넘게 지나면 0."""

    def __init__(self, n_consec=5, max_dist=0.8, gap=0.25):
        self.n, self.max_dist, self.gap = n_consec, max_dist, gap
        self.run, self.last_t = 0, None

    def update(self, now, det_t, travelled):
        """now = 지금 시각, det_t = 테이블 마커가 마지막으로 잡힌 시각(없으면 None), travelled = 간 거리 m."""
        if det_t is not None and det_t != self.last_t:      # 새로 잡힘
            self.run = self.run + 1 if (self.last_t is not None and det_t - self.last_t <= self.gap) else 1
            self.last_t = det_t
        elif self.last_t is not None and now - self.last_t > self.gap:
            self.run = 0                                        # 한동안 안 보임 (테이블 끝에서 깜빡임)
        if self.run >= self.n:
            return 'found'
        if travelled >= self.max_dist:
            return 'too_far'
        return 'go'


def dock_error(marker_now_base, marker_taught_base):
    """지금과 가르친 때의 '로봇 기준 마커' → 가르친 자리가 지금 로봇에서 어디인가 (앞 m, 왼쪽 m, 각도 rad, 평면).
    마커는 고정: 지금 로봇 기준 가르친 로봇 = (Rn·Rt⁻¹, pn − Rn·Rt⁻¹·pt). 0 이면 딱 그 자리."""
    (pn, qn), (pt, qt) = marker_now_base, marker_taught_base
    dyaw = q_yaw(qn) - q_yaw(qt)
    dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
    c, s = math.cos(dyaw), math.sin(dyaw)
    return (float(pn[0] - (c * pt[0] - s * pt[1])), float(pn[1] - (s * pt[0] + c * pt[1])), dyaw)


# ---------- 줄(lane) 도킹: 예전 팀 프로젝트(ros-repo-2 fleet_agent/docking) 방식 (12-14 D103) ----------
# 가르치기: 최종 자리에 손으로 반듯하게 → 로봇이 곧게 후진해 '줄 자리'(중간점) → 거기서 천장 마커를 잼.
# 도킹: 천장으로 줄 자리에 섬 → 멈춰서 재고 → 줄을 따라 곧게 (옆 오차만 살짝, 최대 몇 도) → 멈춰서 재고 마무리.
def se2(x, y, th):
    return (float(x), float(y), math.atan2(math.sin(th), math.cos(th)))


def se2_compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return se2(a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def se2_inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return se2(-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def lane_offset(pose, goal):
    """goal 을 지나고 goal 방향인 직선(줄)에서: (남은 거리 + 앞, 옆 + 왼쪽, 방향 오차 = pose − goal). ros-repo-2 table_dock 과 같음."""
    c, s = math.cos(-goal[2]), math.sin(-goal[2])
    dx, dy = pose[0] - goal[0], pose[1] - goal[1]
    rx, ry = c * dx - s * dy, s * dx + c * dy
    dth = math.atan2(math.sin(pose[2] - goal[2]), math.cos(pose[2] - goal[2]))
    return -rx, ry, dth


def lane_cmd(pose, goal, v, steer_max_deg=6.0, k_lat=3.0, k_head=2.5, w_max=0.25):
    """줄 따라 곧게: 옆으로 벗어난 만큼만 살짝 기울임 (최대 steer_max), 회전 속도 제한. → (v, w).
    ros-repo-2 corridor: LANE_K 3.0, LANE_STEER_DEG 6, LANE_W_MAX 0.25, w = 2.5·(목표 방향 − 지금)."""
    _, lat, dth = lane_offset(pose, goal)
    lim = math.radians(steer_max_deg)
    want = max(-lim, min(lim, -math.atan(k_lat * lat)))       # 왼쪽(+)으로 벗어나면 오른쪽으로 기울임
    if v < 0:
        want = -want                                           # 후진이면 반대로
    err = math.atan2(math.sin(want - dth), math.cos(want - dth))
    return v, max(-w_max, min(w_max, k_head * err))


def ramp_speed(v_prev, left, v_max, dt, accel=0.15, v_min=0.012, k_dec=1.2):
    """부드러운 직진 속도 크기 (부호는 부르는 쪽). 핑키 ros-repo-2 corridor·table_dock 과 같은 모양 (D111):
    출발은 가속 제한(accel m/s²: 급출발하면 바퀴가 미끄러져 옆·방향이 틀어짐), 끝은 남은 거리에 비례해 줄임
    (v_min + k_dec·남은 거리), 최고 v_max. 가장 느려도 v_min (그보다 느리면 바퀴가 안 굴러감)."""
    v = min(v_max, v_min + k_dec * max(0.0, left), abs(v_prev) + accel * dt)
    return max(min(v_min, v_max), v)


def ramp_speed_j(v_prev, a_prev, left, v_max, dt, accel=0.25, jerk=1.0, v_min=0.012, k_dec=1.2):
    """S자 직진 속도 크기 (D117): ramp_speed 에 가속도 변화(jerk) 제한을 더함 → 출발·속도 바뀜이 미끄러움 (실무 AMR 의 S-curve).
    멈출 자리 쪽 한도(v_min + k_dec·남은 거리)는 안전 때문에 그대로 지킴. → (속도, 이번 가속도)."""
    stop_cap = v_min + k_dec * max(0.0, left)              # 멈출 자리 한도: 안전 때문에 바로 지킴
    cap = min(v_max, stop_cap)
    v0 = abs(v_prev)
    # 최고 속도가 낮아져도(가까워져 절반으로) 가속·jerk 제한으로 서서히 줄임 (D122: 예전엔 한 틱에 0.15 → 0.075 '뚝')
    # 목표 가속 = 부호(차)·√(2·jerk·|차|): 차가 줄면 가속도도 미리 줄여 넘치지 않음 (jerk 제한 S자 곡선의 표준식)
    e = cap - v0
    a_want = math.copysign(min(accel, math.sqrt(2.0 * jerk * abs(e))), e)
    a = max(a_prev - jerk * dt, min(a_prev + jerk * dt, a_want))
    a = max(-accel, min(a, accel))
    v = min(stop_cap, v0 + a * dt)
    if v0 <= v_max:
        v = min(v, v_max)                                   # 밑에서 올라올 땐 최고 속도를 안 넘음
    v = max(min(v_min, v_max), v)
    return v, (v - v0) / max(dt, 1e-9)


def ramp_turn(w_prev, err, w_max, dt, alpha=0.8, w_min=0.05, k=1.5):
    """부드러운 제자리 회전 속도 (부호 있음, D111): 각가속 제한 alpha rad/s², 남은 각에 비례(k), 최고 w_max, 가장 느려도 w_min.
    방향이 바뀌면(넘어갔으면) 0 에서 다시 올림."""
    prev = abs(w_prev) if w_prev * err > 0 else 0.0
    w = min(w_max, k * abs(err), prev + alpha * dt)
    return math.copysign(max(w_min, w), err)


def median_pose(recs):
    """여러 장의 마커 기록(x,y,z,roll,pitch,yaw) → 중앙값 (각도는 첫 값 기준으로 펼쳐서)."""
    out = {}
    for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        col = [r[k] for r in recs]
        if k in ('roll', 'pitch', 'yaw'):
            col = [c - 2 * math.pi * round((c - col[0]) / (2 * math.pi)) for c in col]
        out[k] = float(np.median(col))
    out['n'] = len(recs)
    return out


# ---------- 뒤로 빠지며 가르치기 (12-15 D104: ros-repo-2 dock_record 방식, 사용자 안) ----------
# 사람은 최종 자리에 반듯하게 두기만 → 로봇이 곧게 천천히 후진하며 전부 기록:
#   최종(id10 가까이) → id10 이 안 보이게 될 때까지 후진(그 거리 = s_lost) → 중간점 = s_lost − 여유 (id10 이 확실히 보이는 곳)
#   → 시작점 = s_lost + 더 (천장 정렬이 끝나는 곳, 여기서 중간점까지 곧게 들어가며 몸이 줄에 정리됨).
# 도킹: 천장 → 시작점 → 곧게 중간점 → 멈춰서 id10 으로 '줄' 계산·테이블 밖에서 옆 고침 → 거의 직진으로 최종.
# 줄(최종 자세) = 중간점에서 잰 자세 + 가르칠 때 곧게 뒤로 간 거리 (ros-repo-2: d3 = n15 + s_out).
class BackGate:
    """가르치기 후진: 테이블 마커가 lost_gap 초 넘게 새로 안 잡히면 'lost' (마지막으로 잡힌 후진 거리 = last_s),
    처음부터 안 보이면 'no_marker', max_back 을 넘으면 'too_far', 그 밖엔 'go'."""

    def __init__(self, max_back=1.2, lost_gap=0.5):
        self.max_back, self.lost_gap = max_back, lost_gap
        self.last_t, self.last_s, self.n = None, 0.0, 0

    def update(self, now, det_t, s):
        """now = 지금 시각, det_t = 테이블 마커가 마지막으로 잡힌 시각(없으면 None), s = 지금까지 후진한 거리 m."""
        if det_t is not None and det_t != self.last_t:
            self.last_t, self.last_s, self.n = det_t, s, self.n + 1
        if self.last_t is None:
            return 'no_marker' if s > 0.03 else 'go'
        if now - self.last_t > self.lost_gap:
            return 'lost'
        if s >= self.max_back:
            return 'too_far'
        return 'go'


def plan_teach(s_lost, mid_margin=0.10, start_extra=0.20, min_mid=0.10):
    """마지막으로 id10 이 보인 후진 거리 → (중간점 후진 거리, 시작점 후진 거리).
    중간점은 안 보이게 된 곳보다 mid_margin 앞 (천장 정렬이 ±3 cm 틀어져도 id10 이 보이게)."""
    s_mid = s_lost - mid_margin
    if s_mid < min_mid:
        raise ValueError(f'id10 이 {s_lost * 100:.0f} cm 만 빠져도 안 보임 → 중간점을 둘 곳이 없음 (마커·카메라 확인)')
    return s_mid, s_lost + start_extra


def rec_stats(recs):
    """여러 장의 마커 기록 → 중앙값 + 흔들림(표준편차). dock_pose_stats 저장 형식과 같은 키 (x..yaw, *_std, n)."""
    out = median_pose(recs)
    for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        col = [r[k] for r in recs]
        if k in ('roll', 'pitch', 'yaw'):
            col = [c - 2 * math.pi * round((c - col[0]) / (2 * math.pi)) for c in col]
        out[k + '_std'] = float(np.std(col, ddof=1)) if len(col) > 1 else 0.0
    return out


def goal_from_marker(odom, now_rec, taught_rec, cam_xyz, cam_q):
    """지금 odom 자세 + 지금 본 마커 + 가르칠 때 본 마커 → 가르친 로봇 자리의 odom 자세 (x, y, yaw)."""
    rel = dock_error(marker_in_base(now_rec, cam_xyz, cam_q), marker_in_base(taught_rec, cam_xyz, cam_q))
    return se2_compose(odom, rel)


def goal_from_marker_th(odom, now_rec, taught_rec, cam_xyz, cam_q, th):
    """방향 th (odom 기준, 따로 잰 값) 를 주고 위치만 마커 위치로 (D114, 핑키 corridor.match 의 phi_fixed).
    goal_from_marker 는 마커 방향 오차 × 마커까지 거리 만큼 자리가 튐 (천장 3 m 면 1° 에 5 cm) → 방향은 여러 번 잰 평균으로 고정."""
    pn, _ = marker_in_base(now_rec, cam_xyz, cam_q)
    pt, _ = marker_in_base(taught_rec, cam_xyz, cam_q)
    d = math.atan2(math.sin(th - odom[2]), math.cos(th - odom[2]))
    c, s = math.cos(d), math.sin(d)
    return se2_compose(odom, (float(pn[0] - (c * pt[0] - s * pt[1])), float(pn[1] - (s * pt[0] + c * pt[1])), d))


def final_from_mid(mid_goal, s_mid):
    """중간점 자세에서 그 방향으로 곧게 s_mid 앞 = 최종 자리 (가르칠 때 곧게 그만큼 후진했으니)."""
    return se2_compose(mid_goal, se2(s_mid, 0.0, 0.0))


def mid_check(pose, mid_goal, tol_lat=0.005, tol_along=0.01, tol_yaw_deg=0.5):
    """중간점에서 잰 결과 → 고칠 것. 'side' (옆: 줄 따라 빠졌다 다시 들어오며), 'turn' (방향만), 'along' (앞뒤만), 'ok'.
    옆을 먼저 (테이블 밖에서만 고칠 수 있음), 방향·앞뒤는 들어가는 줄이 잡아 주니 느슨하게."""
    remain, lat, dth = lane_offset(pose, mid_goal)
    if abs(lat) > tol_lat:
        return 'side', remain, lat, dth
    if abs(dth) > math.radians(tol_yaw_deg):
        return 'turn', remain, lat, dth
    if abs(remain) > tol_along:
        return 'along', remain, lat, dth
    return 'ok', remain, lat, dth
