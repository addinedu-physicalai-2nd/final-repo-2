"""사람이 한 번 몬 bag → 지역 지도 + 곧은 ⊐ 길 (ROS 없음, 12-16 밤).
1. 5 cm·5° 마다 한 장 (keyframe), 앞 10장으로 만든 작은 지도에 겹쳐 (map_icp) odom 을 고침 → 지역 지도
2. 방 축 = 벽 조각 방향이 가장 많이 몰린 각 (방이 반듯한 직각)
3. 사람이 몬 길을 축 방향(0°, ±90°) 이 같은 구간으로 자름 → 구간마다 옆 위치 중앙값 = 곧은 선 (사람 흔들림은 안 씀)
4. 최종 자리 30장(station_snap)을 지도에 겹쳐 FINAL 자세 → 마지막 선 D 는 FINAL 을 지나는 FINAL 방향 선
5. 꺾는 점 = 이웃 선이 만나는 곳, START = 첫 자세를 첫 선에 내린 곳
"""
import math

import numpy as np

from mobile_robot_navigation import map_icp as mi

# 로봇 뒤 기둥 두 개 (12-16 bag 1943: 로봇 기준 -159~-155°, 158~163°, 0.77~0.80 m). 예전 값(164~173, -153~-145)은
# 노트북에 남아 있던 다른 robot_state_publisher 의 라이다 방향으로 잰 것 → 둘 다 덮음.
SELF_MASK = ((154.0, 173.0, 0.9), (-161.0, -145.0, 0.9))


def scan_pts(angle_min, angle_inc, ranges, laser_yaw=math.pi, laser_x=0.0, mask=SELF_MASK, r_min=0.15, r_max=5.0):
    r = np.array([np.nan if v is None else v for v in ranges], float)
    a = angle_min + angle_inc * np.arange(len(r)) + laser_yaw
    ok = np.isfinite(r) & (r > r_min) & (r < r_max)
    deg = (np.degrees(a) + 180.0) % 360.0 - 180.0
    for lo, hi, rm in mask:
        ok &= ~((deg >= lo) & (deg <= hi) & (r < rm))
    return np.stack([laser_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], mi.wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def apply(p, pts):
    return np.asarray(pts, float).reshape(-1, 2) @ mi.rot(p[2]).T + np.array(p[:2])


def keyframes(odom, scans, d=0.05, th=math.radians(5)):
    """odom = [(t, x, y, yaw)], scans = [(t, pts)] → [(t, odom 자세, pts)]"""
    od = np.asarray(odom, float)
    ot = od[:, 0]

    def at(t):
        i = min(max(int(np.searchsorted(ot, t)), 1), len(ot) - 1)
        a, b = od[i - 1], od[i]
        w = (t - a[0]) / max(b[0] - a[0], 1e-6)
        return (a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * mi.wrap(b[3] - a[3]))

    out, last = [], None
    for t, p in scans:
        o = at(t)
        if last is None or math.hypot(o[0] - last[0], o[1] - last[1]) > d or abs(mi.wrap(o[2] - last[2])) > th:
            out.append((t, o, p))
            last = o
    return out


def chain(kf, sub=10, say=print):
    """keyframe 마다 앞 sub 장 지도에 겹쳐 고친 자세 목록. 못 믿으면 odom 짐작 그대로 (그 수 반환)"""
    corr = [kf[0][1]]
    bad = 0
    for k in range(1, len(kf)):
        g = compose(corr[-1], compose(inverse(kf[k - 1][1]), kf[k][1]))
        M = mi.MapRef(np.vstack([apply(corr[j], kf[j][2]) for j in range(max(0, k - sub), k)]))
        o = mi.icp(kf[k][2], M, g)
        if o and o['inlier'] > 0.5 and o['rms'] < 0.02 and math.hypot(o['pose'][0] - g[0], o['pose'][1] - g[1]) < 0.12:
            corr.append(o['pose'])
        else:
            corr.append(g)
            bad += 1
    say('🗺️', f'지도: {len(kf)}장, 겹치기 실패 {bad}장 (odom 그대로)')
    return corr, bad


def carve(kf, corr, cell=0.03, say=print):
    """사람처럼 잠깐 있던 것 빼기: 다른 때 광선이 그 칸을 '지나간' 횟수가 맞은 횟수보다 많으면 뺌 (빈 곳 깎기).
    12-16 bag: 키보드 들고 따라 걸은 사람·통로 입구에 서 있던 사람이 지도에 벽처럼 남았음."""
    hits = [apply(corr[k], kf[k][2]) for k in range(len(kf))]
    P = np.vstack(hits)
    o = P.min(0) - 0.5
    shape = (np.floor((P.max(0) + 0.5 - o) / cell) + 2).astype(int)
    hit = np.zeros(shape, np.int32)
    thru = np.zeros(shape, np.int32)
    for k in range(len(kf)):
        H = hits[k]
        kk = np.unique(np.floor((H - o) / cell).astype(int), axis=0)
        hit[kk[:, 0], kk[:, 1]] += 1
        c = np.array(corr[k][:2])
        d = H - c
        L = np.hypot(d[:, 0], d[:, 1])
        ts = np.arange(0.2, 1.0, 0.5 * cell / max(1e-6, float(L.max())))
        for t0 in (ts,):
            Q = c + d[:, None, :] * t0[None, :, None]
            far = (L[:, None] * (1.0 - t0[None, :])) > 2.5 * cell     # 맞은 점 바로 앞은 안 깎음
            q = np.floor((Q[far] - o) / cell).astype(int)
            q = np.unique(q, axis=0)
            thru[q[:, 0], q[:, 1]] += 1
    kP = np.floor((P - o) / cell).astype(int)
    keep = thru[kP[:, 0], kP[:, 1]] <= 2 * hit[kP[:, 0], kP[:, 1]] + 2
    say('🧹', f'잠깐 있던 점 뺌: {int((~keep).sum())}/{len(P)}')
    return P[keep]


def room_axis(map_pts):
    """벽 조각 법선 방향 (90° 로 접음) 이 가장 많이 몰린 각 rad"""
    M = mi.MapRef(mi.vox(map_pts, 0.03))
    ang = np.degrees(np.arctan2(M.N[:, 1], M.N[:, 0])) % 90.0
    h, e = np.histogram(ang, bins=180, range=(0, 90))
    a = e[np.argmax(h)] + 0.25
    return math.radians(a - 90.0 if a > 45.0 else a)


def segments(corr, axis, tol=math.radians(7.0), min_len=0.3, gap=6):
    """사람이 몬 길 → 축 방향이 같은 구간 [(축 방향 rad (축 기준), [keyframe 번호])]"""
    runs = []
    cur = None
    for k, p in enumerate(corr):
        rel = mi.wrap(p[2] - axis)
        q = round(rel / (math.pi / 2))
        ok = abs(rel - q * math.pi / 2) < tol
        lab = (q % 4) if ok else None
        if cur is not None and lab == cur[0]:
            cur[1].append(k)
        else:
            if cur is not None and cur[0] is not None:
                runs.append(cur)
            cur = [lab, [k]]
    if cur is not None and cur[0] is not None:
        runs.append(cur)
    out = []
    for lab, ks in runs:
        L = sum(math.hypot(corr[ks[i + 1]][0] - corr[ks[i]][0], corr[ks[i + 1]][1] - corr[ks[i]][1]) for i in range(len(ks) - 1))
        if L >= min_len:
            if out and out[-1][0] == lab and ks[0] - out[-1][1][-1] <= gap:   # 같은 방향이 잠깐 끊긴 것 (흔들림) → 이음
                out[-1][1].extend(ks)
            else:
                out.append([lab, list(ks)])
    return [(mi.wrap(lab * math.pi / 2), ks) for lab, ks in out]


def line_meet(p1, h1, p2, h2):
    """점 p1 지나는 방향 h1 선 과 p2 지나는 h2 선이 만나는 점"""
    d1 = np.array([math.cos(h1), math.sin(h1)])
    d2 = np.array([math.cos(h2), math.sin(h2)])
    A = np.stack([d1, -d2], axis=1)
    s = np.linalg.solve(A, np.array(p2) - np.array(p1))
    return tuple(np.array(p1) + s[0] * d1)


def corners(lines, s0):
    p, H = lines[0]
    u = np.array([math.cos(H), math.sin(H)])
    out = [tuple(np.array(p) + float((np.asarray(s0) - np.array(p)) @ u) * u)]
    for i in range(len(lines) - 1):
        out.append(line_meet(lines[i][0], lines[i][1], lines[i + 1][0], lines[i + 1][1]))
    return out


def turn_room(static, c):
    """꺾는 점 c 에서 제자리 회전 때 몸 원(대각선 반 0.46 m) 밖 여유 m"""
    S = np.asarray(static)
    return float(np.hypot(S[:, 0] - c[0], S[:, 1] - c[1]).min() - math.hypot(0.35, 0.30))


def shift_for_room(lines, static, want=0.25, max_shift=0.2, step=0.05, say=print):
    """가운데 선(처음·마지막 빼고)을 옆으로 옮겨 양 끝 회전 여유를 want 까지 늘림 (사람 운전 선에서 덜 옮길수록 좋음).
    12-16: 사람 C 선(중앙값)이면 3번 회전 여유 9 cm (오른쪽 0.55 m 에 튀어나온 것) → 15 cm 위로 옮겨 24 cm."""
    lines = list(lines)
    for i in range(1, len(lines) - 1):
        p, H = lines[i]
        n = np.array([-math.sin(H), math.cos(H)])
        best, bs = 0.0, -1e9
        for d in np.arange(-max_shift, max_shift + 1e-9, step):
            L2 = list(lines)
            L2[i] = (tuple(np.array(p) + d * n), H)
            c = corners(L2, L2[0][0])
            g = min(turn_room(static, c[i]), turn_room(static, c[i + 1]))
            sc = min(g, want) - 0.1 * abs(d)
            if sc > bs + 1e-9:
                best, bs = float(d), sc
        if abs(best) > 1e-9:
            say('↔️', f'선 {i}: 회전 여유 때문에 옆으로 {best * 100:+.0f} cm')
        lines[i] = (tuple(np.array(p) + best * n), H)
    return lines


def front_gap(pts, margin=0.02, half_l=0.35, half_w=0.30):
    """몸 앞쪽 (몸 폭 + margin 안) 가장 가까운 점까지 남은 거리 m (예전 teach_core.front_gap, 12-17 옮김)."""
    if pts is None or len(pts) == 0:
        return math.inf
    m = (pts[:, 0] > half_l) & (np.abs(pts[:, 1]) < half_w + margin)
    return float(pts[m, 0].min() - half_l) if m.any() else math.inf


def build(odom, scans, final_pts, names=('A', 'B', 'C', 'D'), say=print):
    """반환 route dict (json 으로 저장): map 점, legs [{name, a, b, heading, gate?, final?}], start, final{pose, pts, front_gap}"""
    kf = keyframes(odom, scans)
    corr, bad = chain(kf, say=say)
    P = np.vstack([apply(corr[k], kf[k][2]) for k in range(len(kf))])
    static = carve(kf, corr, say=say)        # 시험용 세상·여유 확인용 (겹치기는 전부 씀, Huber 가 사람 점을 견딤)
    axis = room_axis(P)
    # 최종 자리
    M = mi.MapRef(P)
    g = corr[-1]
    res = None
    for _ in range(3):
        res = mi.icp(final_pts, M, g)
        if res is None:
            raise ValueError('최종 자리 30장을 지도에 못 겹침')
        g = res['pose']
    final = g
    say('🏁', f"FINAL 지도 자세 ({final[0]:.3f}, {final[1]:.3f}, {math.degrees(final[2]):.2f}°), 겹침 {res['inlier'] * 100:.0f}% "
              f"rms {res['rms'] * 1000:.1f} mm")
    # 길 = 사람이 간 길 (D134: 곧은 선 + 제자리 90° 로 바꾸면 사람이 안 지나간 곳을 쓸어 책상 상판에 닿음)
    hl = human_route(corr, final, say=say)
    legs = [{'name': L['name'], 'path': np.asarray(L['path']).round(4).tolist(), 'gate': bool(L.get('gate', False)),
             'final': bool(L.get('final', False)), 'turn': bool(L.get('turn', True)), 'fix': bool(L.get('fix', True)),
             'vcap': np.asarray(L.get('vcap', np.zeros(len(L['path'])))).round(3).tolist()} for L in hl]
    mp = mi.vox(P, 0.02)
    return {'map': mp.round(4).tolist(), 'static': mi.vox(static, 0.02).round(4).tolist(), 'legs': legs, 'axis': axis,
            'start': list(corr[0]),
            'final': {'pose': list(final), 'pts': np.asarray(final_pts).round(4).tolist(),
                      'front_gap': float(front_gap(np.asarray(final_pts)))},
            'path': [list(c) for c in corr], 'keyframe_fail': bad}


# ---------- 사람이 간 길 그대로 (12-16 21:15, D134) ----------
# 2D 라이다(24 cm 높이)는 책상 상판처럼 위로 튀어나온 것을 못 봄 → 곧은 선 + 제자리 90° 로 바꾼 길은 사람이 안 지나간 곳을 쓸어 1번 코너에서 책상에 닿음.
# 그래서: 사람이 지나간 몸 자리만 씀. 곧은 구간만 흔들림을 펴고(몇 cm 안), 제자리 회전은 사람이 제자리에서 돈 곳에서만.

def spots(corr, still=0.015, min_kf=3, min_turn=math.radians(20)):
    """사람이 제자리에서 돈 곳: [(첫 번호, 끝 번호, 위치)]"""
    out, run = [], []
    for k in range(1, len(corr)):
        if math.hypot(corr[k][0] - corr[k - 1][0], corr[k][1] - corr[k - 1][1]) < still:
            run.append(k)
            continue
        if len(run) >= min_kf and abs(mi.wrap(corr[run[-1]][2] - corr[run[0] - 1][2])) > min_turn:
            out.append((run[0] - 1, run[-1], tuple(np.mean([corr[j][:2] for j in [run[0] - 1] + run], axis=0))))
        run = []
    if len(run) >= min_kf and abs(mi.wrap(corr[run[-1]][2] - corr[run[0] - 1][2])) > min_turn:
        out.append((run[0] - 1, run[-1], tuple(np.mean([corr[j][:2] for j in [run[0] - 1] + run], axis=0))))
    return out


def resample(P, step=0.02):
    P = np.asarray(P, float)
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    if d[-1] < 1e-6:
        return P[:1]
    s = np.arange(0, d[-1], step)
    s = np.r_[s, d[-1]]
    return np.stack([np.interp(s, d, P[:, 0]), np.interp(s, d, P[:, 1])], axis=1)


def smooth(P, win=0.20, step=0.02):
    """끝점은 두고 이동 평균 (창 win m)"""
    P = np.asarray(P, float)
    h = max(1, int(win / step / 2))
    Q = P.copy()
    for i in range(1, len(P) - 1):
        a, b = max(0, i - h), min(len(P), i + h + 1)
        k = min(i - a, b - 1 - i)
        Q[i] = P[i - k:i + k + 1].mean(0)
    return Q


def straighten(P, step=0.02, tol=math.radians(2.5), min_len=0.4, max_dev=0.04):
    """방향이 거의 같은 구간(min_len 넘게)은 맞춘 직선 위로 (사람 길에서 max_dev 넘게 안 벗어나게)"""
    P = np.asarray(P, float).copy()
    if len(P) < 3:
        return P
    hd = np.arctan2(*np.gradient(P, axis=0)[:, ::-1].T)
    i = 0
    while i < len(P):
        j = i
        while j + 1 < len(P) and abs(mi.wrap(hd[j + 1] - hd[i])) < tol:
            j += 1
        if (j - i) * step >= min_len:
            Q = P[i:j + 1]
            c = Q.mean(0)
            _, v = np.linalg.eigh((Q - c).T @ (Q - c))
            u = v[:, 1]
            proj = c + np.outer((Q - c) @ u, u)
            if np.hypot(*(proj - Q).T).max() <= max_dev:
                P[i:j + 1] = proj
        i = j + 1
    return P


def rdp(P, eps):
    """선 줄이기 (Ramer-Douglas-Peucker): 사람 점에서 eps 안으로 꺾인 직선들"""
    P = np.asarray(P, float)
    if len(P) < 3:
        return P
    a, b = P[0], P[-1]
    d = b - a
    L = np.hypot(*d)
    dist = np.hypot(*(P - a).T) if L < 1e-9 else np.abs(d[0] * (P[:, 1] - a[1]) - d[1] * (P[:, 0] - a[0])) / L
    i = int(np.argmax(dist))
    if dist[i] <= eps:
        return np.vstack([a, b])
    return np.vstack([rdp(P[:i + 1], eps)[:-1], rdp(P[i:], eps)])


def pivots(P, min_turn=math.radians(10)):
    """꺾인 직선 점들 중 방향이 min_turn 넘게 바뀌는 곳 번호 (사람이 키보드로 제자리에서 돌던 곳)"""
    out = []
    for i in range(1, len(P) - 1):
        h1 = math.atan2(*(P[i] - P[i - 1])[::-1])
        h2 = math.atan2(*(P[i + 1] - P[i])[::-1])
        if abs(mi.wrap(h2 - h1)) > min_turn:
            out.append(i)
    return out


def human_route(corr, final, names=('L1', 'L2', 'L3', 'L4', 'L5'), say=print, eps=0.015, split=False, fillet=0.4, arc_v=0.10,
                l2_shift=0.25, l2_straight=True):
    """사람 길 → 구간 목록 (제자리 회전 곳에서 자름). 마지막 구간 끝은 FINAL 을 지나는 FINAL 방향 선으로."""
    sp = spots(corr)
    cuts = [0] + [x for a, b, _ in sp for x in (a, b)] + [len(corr) - 1]
    legs = []
    for i in range(0, len(cuts), 2):
        a, b = cuts[i], cuts[i + 1]
        P = [corr[k][:2] for k in range(a, b + 1)]
        if i > 0:
            P[0] = sp[i // 2 - 1][2]                 # 제자리 회전한 곳에서 시작
        if i + 2 < len(cuts):
            P[-1] = sp[i // 2][2]                    # 다음 회전 곳에서 끝
        # 사람 점을 1.5 cm 안 꺾인 직선으로 (흔들림 펴기) → 10° 넘게 꺾이는 곳은 제자리 회전(서서 맞추지 않음)으로 자름 (D136:
        # 1번 코너를 굽은 길로 천천히 따라가면 35 초 → 사람처럼 '돌고 곧게' 로). 각 조각은 2 cm 점으로.
        # split=False (기본): 굽은 곳은 사람 길(펴고 다듬은) 그대로 천천히 — 12-17 가짜 로봇: 꺾임마다 돌면 키보드로 몬 1번 코너의
        # 작은 꺾임 자리와 몇 cm 달라 사람 길 밖 6 cm. 빠르게 하려면 사람이 '곧게 + 넓은 곳에서 제자리 회전' 으로 다시 가르치기.
        if not split:
            Q = straighten(smooth(resample(P)))
            legs.append({'name': f'L{len(legs) + 1}', 'path': Q, 'turn': True, 'part': i // 2, 'fix': True})
            continue
        V = rdp(np.asarray(P, float), eps)
        cut = [0] + pivots(V) + [len(V) - 1]
        for q in range(len(cut) - 1):
            seg = resample(V[cut[q]:cut[q + 1] + 1])
            if len(seg) < 2:
                continue
            legs.append({'name': f'L{len(legs) + 1}', 'path': seg, 'turn': True, 'part': i // 2,
                         'fix': q == 0})          # 사람이 크게 돈 곳(제자리 회전 곳) 다음만 서서 맞춤
    # 2번(가운데) 제자리 회전 곳은 반지름 fillet 곡선으로 (12-17 사용자: 여유 주고 곡선, 빠르게). 곡선이 끝난 곳에서 서서 맞춤 (id1).
    if fillet and len(legs) >= 3:
        a_, b_ = legs[0]['path'], legs[1]['path']
        C = a_[-1]
        u1 = a_[-1] - a_[max(0, len(a_) - 11)]
        u1 /= np.hypot(*u1)
        u2 = b_[min(len(b_) - 1, 10)] - b_[0]
        u2 /= np.hypot(*u2)
        if l2_shift:
            # L2 를 왼쪽으로 평행 이동 (12-17 사용자: 2→3 오른쪽 라이다 여유 26~28 cm, 왼쪽 60~140 cm → 2번에서 좌로 일찍 꺾기).
            # 관문(FINAL 선) 0.2~1.0 m 앞에서 원래 길로 부드럽게 돌아옴. 꺾는 점 C 도 두 선(L1, 옮긴 L2)이 만나는 곳으로
            n2 = np.array([-u2[1], u2[0]])
            uf = np.array([math.cos(final[2]), math.sin(final[2])])
            nf = np.array([-uf[1], uf[0]])
            dist = np.abs((b_ - np.array(final[:2])) @ nf)
            wsh = np.clip((dist - 0.20) / 0.80, 0, 1)
            wsh = wsh * wsh * (3 - 2 * wsh)            # 부드럽게 (0.4 m 로 돌아오면 11° S 자 → 가짜 로봇 방향 4.7°)
            b_ = b_ + l2_shift * wsh[:, None] * n2
            A = np.array([[u1[0], -u2[0]], [u1[1], -u2[1]]])
            a_k = np.linalg.solve(A, l2_shift * n2)[0]
            C = C + u1 * a_k
            say('↖️', f'L2 를 왼쪽으로 {l2_shift * 100:.0f} cm (2번 곡선을 {-a_k * 100:.0f} cm 일찍)')
        th = math.atan2(u1[0] * u2[1] - u1[1] * u2[0], float(u1 @ u2))     # 꺾는 각 (+ 왼쪽)
        t = fillet * math.tan(abs(th) / 2)
        P1, P2 = C - u1 * t, C + u2 * t
        kb = int(np.argmin(np.hypot(*(b_ - P2).T)))
        while kb + 1 < len(b_) and float((b_[kb + 1] - P2) @ u2) < 0.01:   # P2 뒤로 돌아가는 점 빼기
            kb += 1
        # 곡선 끝 방향(u2) 으로 L2 를 시작: 처음 0.4 m 는 u2 직선 → 사람 길로 천천히 섞음 (C++ start_heading = 처음 10 cm).
        # 12-17 11:23 실기: 곡선 끝 ~1° 인데 L2 시작 7.9° → 서서 맞출 때 7.8° 다시 돌기 (7 초)
        nb = resample(np.vstack([[P2], b_[kb + 1:]]))
        run = min(0.15, 0.5 * float(np.hypot(*(nb[-1] - nb[0]))))   # 곡선 뒤 곧게 가는 길이 (아래)
        sd = np.r_[0, np.cumsum(np.hypot(*np.diff(nb, axis=0).T))]
        w = np.clip((sd - run - 0.10) / 0.30, 0, 1)[:, None]        # 곧게 + L2 처음 10 cm 는 u2 그대로
        nb = resample((1 - w) * (P2 + np.outer(sd, u2)) + w * nb)
        nrm = np.array([-u1[1], u1[0]]) * (1 if th > 0 else -1)
        ctr = P1 + nrm * fillet
        a0 = math.atan2(*(P1 - ctr)[::-1])
        arc = np.array([ctr + fillet * np.array([math.cos(a0 + th * k / 20), math.sin(a0 + th * k / 20)]) for k in range(21)])
        ka = int(np.argmin(np.hypot(*(a_ - P1).T)))
        while ka > 0 and float((a_[ka - 1] - P1) @ u1) > -0.01:    # P1 을 넘는 점 빼기 (곡선 시작 지그재그, 12-17: −65° 튐)
            ka -= 1
        # 곡선 뒤 run 만큼 곧게 (u2) 가서 섬 → 도는 게 끝나고 방향이 자리 잡은 뒤 서서 맞춤 (곡선 끝에서 바로 서면 몸이 3~4° 덜 돎)
        legs[0]['path'] = resample(np.vstack([a_[:ka], arc, [P2 + u2 * run]]))
        on_arc = np.abs(np.hypot(*(legs[0]['path'] - ctr).T) - fillet) < 0.01
        on_arc &= np.arange(len(legs[0]['path'])) >= len(resample(a_[:ka])) - 1
        legs[0]['vcap'] = np.where(on_arc, arc_v, 0.0)        # 만든 곡선은 곡률 규칙 대신 이 속도 (사람 길 곡률 규칙은 1번 코너용)
        sd = np.r_[0, np.cumsum(np.hypot(*np.diff(nb, axis=0).T))]
        legs[1]['path'] = np.vstack([[P2 + u2 * run], nb[sd > run + 0.005]])
        if l2_straight:
            # 12-17 사용자: 2→3 은 사람 길(오른쪽으로 갔다 30° 로 꺾음) 대신 곡선 끝 방향(u2) 그대로 직진 → 칸 선에서 좌로 돌고 곧게.
            # 칸 선(관문)까지 + 0.2 m (아래 관문 찾기가 칸 선에서 자름). 오른쪽 여유 33~35 cm, 관문 회전 원 여유 26 cm (지도)
            S = legs[1]['path'][0]
            uf = np.array([math.cos(final[2]), math.sin(final[2])])
            nf = np.array([-uf[1], uf[0]])
            den = float(u2 @ nf)
            L2len = (float((np.array(final[:2]) - S) @ nf) / den + 0.2) if abs(den) > 0.1 else 1.5
            legs[1]['path'] = resample(np.vstack([S, S + u2 * L2len]))
            say('➡️', f'L2 직선 {L2len - 0.2:.2f} m (곡선 끝 방향 그대로)')
        legs[1]['turn'] = False                    # 곡선으로 이미 그 방향 → 돌지 않고 서서 맞춤만
        say('↪️', f'2번 코너 곡선: 반지름 {fillet:.2f} m, {math.degrees(th):+.0f}° (꺾는 점에서 {t:.2f} m 앞·뒤)')
    # 마지막: 관문 = 앞 길이 FINAL 선(최종 방향)을 지나는 곳 → 거기서 딱 최종 방향으로 돌고 곧게 칸까지 (12-17 사용자).
    # 사람이 돈 곳(3.33, −0.81)은 칸 선에서 9 cm 옆이라 비스듬히 들어가야 했음 → 9 cm 앞에서 돎.
    u = np.array([math.cos(final[2]), math.sin(final[2])])
    n = np.array([-u[1], u[0]])
    last = max(L['part'] for L in legs)
    legs = [L for L in legs if L['part'] < last] if last > 0 else legs
    gate = None
    for k in range(len(legs) - 1, -1, -1):
        Q = legs[k]['path']
        lat = (Q - np.array(final[:2])) @ n
        cross = [i for i in range(1, len(Q)) if lat[i - 1] * lat[i] <= 0]
        if cross:
            j_ = cross[-1]
            gate = np.array(final[:2]) + float((Q[j_] - np.array(final[:2])) @ u) * u
            legs = legs[:k + 1]
            legs[k]['path'] = np.vstack([Q[:j_], [gate]])
            say('🚪', f'관문 = FINAL 선 위 ({gate[0]:.3f}, {gate[1]:.3f}), 사람 길에서 {abs(lat[j_]) * 100:.1f} cm')
            break
    if gate is None:
        raise ValueError('사람 길이 FINAL 선을 지나지 않음 (관문을 못 정함)')
    along_g = float((gate - np.array(final[:2])) @ u)
    legs.append({'name': 'D', 'path': np.array(final[:2]) + np.outer(np.r_[np.arange(along_g, -0.01, 0.02), 0.0], u),
                 'turn': True, 'fix': True, 'part': last})
    for i_, L in enumerate(legs):
        L['name'] = f'L{i_ + 1}'
    say('🚪', f'칸까지 곧게 {-along_g:.2f} m')
    legs[-1]['gate'] = legs[-1]['final'] = True
    say('🧭', f'제자리 회전 곳 {len(sp)}: ' + ', '.join(f'({p[0]:.2f}, {p[1]:.2f})' for _, _, p in sp))
    for L in legs:
        Lp = L['path']
        say('📏', f"{L['name']}: {np.hypot(*np.diff(Lp, axis=0).T).sum():.2f} m, 점 {len(Lp)}")
    return legs


def write_txt(R, path):
    """v3: 구간 = 점 목록 (C++ openarm_dock). leg <이름> <관문> <최종> <앞에서 제자리 회전> <돈 뒤 서서 맞춤> <점 수> + 점 줄 (x y [최대 속도])"""
    L = ['# openarm route v3 (build_openarm_route, 사람 길). x y th: 지도 좌표 m, rad']
    L.append('start %.5f %.5f %.6f' % tuple(R['start']))
    fp = R['final']['pose']
    L.append('final %.5f %.5f %.6f %.4f' % (fp[0], fp[1], fp[2], R['final']['front_gap']))
    for g in R['legs']:
        P = np.asarray(g['path'])
        L.append('leg %s %d %d %d %d %d' % (g['name'], int(g.get('gate', False)), int(g.get('final', False)), int(g.get('turn', True)),
                                             int(g.get('fix', True)), len(P)))
        vc = np.asarray(g.get('vcap', np.zeros(len(P))))
        L += ['%.4f %.4f' % (a, b) if c <= 0 else '%.4f %.4f %.3f' % (a, b, c) for (a, b), c in zip(P, vc)]
    for key, P in (('map', np.asarray(R['map'])), ('fpts', mi.vox(np.asarray(R['final']['pts']), 0.01)),
                   ('static', np.asarray(R.get('static', [])).reshape(-1, 2))):
        L.append('%s %d' % (key, len(P)))
        L += ['%.4f %.4f' % (a, b) for a, b in P]
    H = np.asarray(R.get('path', [])).reshape(-1, 3)             # 사람이 몬 자세 (시험: 지나가 본 몸 자리)
    L.append('human %d' % len(H))
    L += ['%.4f %.4f %.5f' % (a, b, c) for a, b, c in H]
    with open(path, 'w') as fh:
        fh.write('\n'.join(L) + '\n')
