"""오픈암 도킹 = 라이다 teach & repeat 판단 (ROS 없음, 12-16).
가르친 기록(openarm_teach json): 움직이며 5 Hz 로 odom + 라이다 점, 멈춤 4곳(final·corner_in·corner_out·start)은 30장.
도킹 = 그 길을 거꾸로: start 에서 큰 범위 겹치기(격자 탐색 → 점-선 ICP, ros-repo-2 scan_match)로 '가르친 odom 좌표' 안 내 자리를 찾고,
가는 동안 가까운 기록 스캔과 ICP 로 계속 고침, 마지막은 final 30장과 ICP.
자세는 (x, y, th). T = 지금 odom → 가르친 odom 변환.
"""
import math

import numpy as np

from mobile_robot_docking import scan_match as sm


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """a ∘ b (a 좌표계 안의 b)"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def apply(p, pts):
    c, s = math.cos(p[2]), math.sin(p[2])
    P = np.asarray(pts, float).reshape(-1, 2)
    return P @ np.array([[c, -s], [s, c]]).T + np.array(p[:2])


# ---------- 기록 ----------
def merged_scan(snap, max_frames=30):
    """멈춤 기록 한 곳의 스캔 여러 장 → 점 하나로 (로봇 기준)"""
    pts = [np.asarray(f['scan'], float) for f in snap['frames'][:max_frames] if f.get('scan')]
    return np.vstack(pts) if pts else np.zeros((0, 2))


def route(teach):
    """가르친 기록 → 도킹 길 (가르친 odom 좌표). 반환 dict:
    legA = start → corner_out 앞으로 가는 점들 [(x, y)], turn_to = corner_in 방향, legB = corner_in → final 점들,
    refs = [(자세, 점)] 길 위 기록 스캔 (ICP 용), snaps = 멈춤 기록 {이름: (자세, 점)}"""
    sn = {s['name']: s for s in teach['snaps']}
    snaps = {k: (tuple(sn[k]['odom']), merged_scan(sn[k])) for k in ('final', 'corner_in', 'corner_out', 'start')}
    P = [p for p in teach['path'] if p.get('odom') and p.get('scan')]
    t_cin = None
    # 가르칠 때 순서: final → (leg1 후진) → corner_in → 돎 → corner_out → (leg2 후진) → start
    ci, co = np.array(snaps['corner_in'][0][:2]), np.array(snaps['corner_out'][0][:2])
    leg1 = [p for p in P if abs(wrap(p['odom'][2] - snaps['final'][0][2])) < math.radians(20)
            and np.hypot(*(np.array(p['odom'][:2]) - ci)) > 0.02]
    leg2 = [p for p in P if abs(wrap(p['odom'][2] - snaps['corner_out'][0][2])) < math.radians(20)
            and np.hypot(*(np.array(p['odom'][:2]) - co)) > 0.02]
    del t_cin
    legA = [tuple(snaps['start'][0][:2])] + [tuple(p['odom'][:2]) for p in reversed(leg2)] + [tuple(co)]
    legB = [tuple(ci)] + [tuple(p['odom'][:2]) for p in reversed(leg1)] + [tuple(snaps['final'][0][:2])]
    refs = [(tuple(p['odom']), np.asarray(p['scan'], float)) for p in leg1 + leg2]
    refs += [snaps[k] for k in snaps]
    return {'legA': thin(legA), 'legB': thin(legB), 'turn_to': snaps['corner_in'][0][2],
            'head_A': snaps['corner_out'][0][2], 'refs': refs, 'snaps': snaps}


def thin(pts, step=0.02):
    """2 cm 보다 촘촘한 점은 덜어냄 (처음·끝은 둠)"""
    out = [pts[0]]
    for p in pts[1:-1]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= step:
            out.append(p)
    out.append(pts[-1])
    return out


def nearest_ref(refs, pose, max_d=0.25, max_th=math.radians(25)):
    """지금 (가르친 좌표) 자세에 가장 가까운 기록 스캔"""
    best, bd = None, 1e9
    for r in refs:
        d = math.hypot(r[0][0] - pose[0], r[0][1] - pose[1])
        if d < bd and abs(wrap(r[0][2] - pose[2])) < max_th:
            best, bd = r, d
    return best if bd <= max_d else None


# ---------- 겹치기 ----------
def raster(ref_pts, cell=0.02, grow=2):
    """정답 점 → 칸 집합 (주변 grow 칸까지). 격자 탐색 점수용"""
    P = np.asarray(ref_pts, float)
    k = np.floor(P / cell).astype(np.int64)
    s = set()
    for dx in range(-grow, grow + 1):
        for dy in range(-grow, grow + 1):
            if dx * dx + dy * dy <= grow * grow:
                s.update(map(tuple, k + np.array([dx, dy])))
    return s, cell


def coarse(cur, ref, guess=(0.0, 0.0, 0.0), xy=0.6, xy_step=0.05, th=math.radians(25), th_step=math.radians(2.5), r=3.0):
    """큰 범위 격자 탐색: 지금 점을 정답 위에 놓았을 때 정답 칸에 들어가는 비율이 가장 큰 자세 (정답 기준 지금 로봇).
    시작점처럼 '대충 놓은' 자리용. 반환 (자세, 점수)"""
    C = sm.trim(cur, r=r, n=250, cell=0.02)
    occ, cell = raster(sm.trim(ref, r=r + 0.6, n=3000, cell=0.02))
    best, bs = guess, -1.0
    ths = np.arange(-th, th + 1e-9, th_step) + guess[2]
    offs = np.arange(-xy, xy + 1e-9, xy_step)
    for t in ths:
        c, s = math.cos(t), math.sin(t)
        R = C @ np.array([[c, -s], [s, c]]).T
        for ox in offs:
            for oy in offs:
                k = np.floor((R + np.array([guess[0] + ox, guess[1] + oy])) / cell).astype(np.int64)
                sc = sum(1 for q in map(tuple, k) if q in occ) / max(1, len(k))
                if sc > bs:
                    bs, best = sc, (guess[0] + ox, guess[1] + oy, wrap(t))
    return best, bs


def refine(cur, ref, guess, r=3.0, max_t=0.15, max_th=math.radians(10)):
    """guess(정답 기준 지금 로봇) 근처에서 점-선 ICP → 정답 기준 지금 로봇 자세 + 결과 dict"""
    P = apply(guess, cur)
    res = sm.icp(P, ref, r=r, max_t=max_t, max_th=max_th)
    if 'x' not in res:
        return None, res
    return compose((res['x'], res['y'], res['th']), guess), res


def locate(cur, ref_pose, ref_pts, guess_teach, r=3.0):
    """기록 스캔 (가르친 자세 ref_pose, 점 ref_pts) 에 지금 스캔을 겹쳐 가르친 좌표 안 지금 자세. guess_teach = 짐작.
    반환 (자세 또는 None, 결과)"""
    rel_guess = compose(inverse(ref_pose), guess_teach)
    rel, res = refine(cur, ref_pts, rel_guess, r=r)
    if rel is None or not res.get('ok'):
        return None, res
    return compose(ref_pose, rel), res


# ---------- 따라가기 ----------
def along(path, pose):
    """길(점 목록) 위 가장 가까운 곳: (그 구간 번호, 길 따라 간 거리 s, 남은 거리, 옆 오차 + = 길 왼쪽)"""
    best = None
    s_acc = 0.0
    total = sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]) for i in range(len(path) - 1))
    for i in range(len(path) - 1):
        a, b = np.array(path[i]), np.array(path[i + 1])
        d = b - a
        L = float(np.hypot(*d))
        if L < 1e-9:
            continue
        u = d / L
        t = float(np.clip((np.array(pose[:2]) - a) @ u, 0.0, L))
        q = a + u * t
        e = np.array(pose[:2]) - q
        dist = float(np.hypot(*e))
        lat = float(-u[1] * e[0] + u[0] * e[1])
        if best is None or dist < best[0]:
            best = (dist, i, s_acc + t, lat)
        s_acc += L
    _, i, s, lat = best
    return i, s, total - s, lat


def point_at(path, s):
    """길 따라 s 만큼 간 점"""
    for i in range(len(path) - 1):
        a, b = np.array(path[i]), np.array(path[i + 1])
        L = float(np.hypot(*(b - a)))
        if s <= L or i == len(path) - 2:
            t = min(max(s, 0.0), L) / max(L, 1e-9)
            return tuple(a + (b - a) * t)
        s -= L
    return tuple(path[-1])


def follow_cmd(path, pose, v_prev, v_max, dt, look=0.25, acc=0.15, w_max=0.3):
    """앞으로 길 따라가기 (pure pursuit) + 끝으로 갈수록 감속 (남은 거리 비례, 조립대 D111 식). 반환 (v, w, 남은 거리)"""
    _, s, rem, _ = along(path, pose)
    tgt = point_at(path, s + look)
    dx, dy = tgt[0] - pose[0], tgt[1] - pose[1]
    c, si = math.cos(pose[2]), math.sin(pose[2])
    lx, ly = c * dx + si * dy, -si * dx + c * dy
    L2 = max(lx * lx + ly * ly, 1e-6)
    v = max(0.0, min(v_max, v_prev + acc * dt, 0.015 + 1.2 * rem))
    k = 2.0 * ly / L2
    w = max(-w_max, min(w_max, v * k))
    if lx < 0.02:                     # 목표가 옆·뒤면 서서 돌기 (길에서 크게 벗어남)
        v = 0.0
        w = max(-w_max, min(w_max, 1.5 * math.atan2(ly, lx)))
    return v, w, rem
