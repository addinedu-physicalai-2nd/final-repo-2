"""라이다로 도킹 자리 바깥 측정 (12-15 D108): 지금 스캔을 가르칠 때 최종 자리 스캔에 겹쳐 '가르친 자리에서 얼마나 벗어났나'를 잼 (2D 점-선 ICP).

예전 팀 프로젝트 ros-repo-2 fleet_agent/docking/scan_match.py (사용자 코드) 를 그대로 가져옴 — 계산은 한 줄도 안 바꿈 (C++ 정답).
카메라(마커)와 다른 센서 → 카메라 쐐기·마커가 움직였는지 알 수 있는 독립 측정. 결과 x 앞·y 왼쪽·th = 가르친 자리 기준 지금 로봇 자세.
점은 로봇 좌표 (x 앞, y 왼쪽, base_footprint). 로봇 자신·너무 가까운 점은 점을 만들 때(노드) 뺌.
"""
import math

import numpy as np

SCAN_R = 0.8            # 이 반지름 안 점만 (노드가 r_max 로 바꿔 넘김)
MAX_PTS = 400           # 지금 스캔: 점이 많으면 고르게 덜어냄
MAX_REF = 900           # 정답지 점
SCHEDULE = [0.08] * 6 + [0.04] * 8 + [0.025] * 8    # 짝 지을 최대 거리 (점점 좁힘. 라이다 잡음 ~1 cm라 2.5 cm까지만)
CELL = 0.01            # 1 cm 칸마다 점 평균 (잡음 줄임)
NORMAL_K = 12          # 벽 조각 = 정답지 점 근처 이만큼
MIN_INLIER = 0.6        # 지금 점 중 정답지 점과 2.5 cm 안에 짝이 있는 비율이 이보다 작으면 못 믿음
MAX_RMS = 0.012         # 짝들의 벽까지 남은 거리 rms (m)
MAX_T = 0.08            # 정답 자리에서 이보다 멀리 벗어났다고 나오면 못 믿음 (잘못 겹친 것)
MAX_TH = math.radians(8.0)


def trim(pts, r=SCAN_R, n=MAX_PTS, cell=CELL):
    """반지름 r 안 점 -> cell 칸마다 평균 (여러 장 합친 스캔의 잡음을 줄임) -> 많으면 고르게 n개"""
    p = np.asarray(pts, dtype=float).reshape(-1, 2)
    p = p[np.hypot(p[:, 0], p[:, 1]) < r]
    if len(p) and cell > 0:
        key = np.floor(p / cell).astype(np.int64)
        _, inv = np.unique(key, axis=0, return_inverse=True)
        inv = inv.reshape(-1)
        cnt = np.bincount(inv)
        p = np.stack([np.bincount(inv, p[:, 0]) / cnt, np.bincount(inv, p[:, 1]) / cnt], axis=1)
    if len(p) > n:
        p = p[np.linspace(0, len(p) - 1, n).astype(int)]
    return p


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def normals(B, k=NORMAL_K):
    """정답지 점마다 근처 k개 점으로 본 작은 벽 조각: (중심, 법선). 중심을 쓰면 정답지 점 하나하나의 잡음이 빠짐"""
    d2 = ((B[:, None, :] - B[None, :, :]) ** 2).sum(-1)
    idx = np.argsort(d2, axis=1)[:, :k]
    N = np.zeros_like(B)
    Cn = np.zeros_like(B)
    for i in range(len(B)):
        nb = B[idx[i]]
        c = nb.mean(0)
        q = nb - c
        w, v = np.linalg.eigh(q.T @ q)
        N[i] = v[:, 0]                    # 가장 작은 고윳값 방향 = 법선
        Cn[i] = c
    return Cn, N


def prep(ref, r=SCAN_R):
    """정답지 준비 (점 고르기 + 벽 조각). 같은 정답지로 여러 번 맞출 때 한 번만"""
    B = trim(ref, r=r, n=MAX_REF)
    if len(B) < 30:
        return B, B, B
    BC, NB = normals(B)
    return B, BC, NB


def icp(cur, ref, th0=0.0, max_th=MAX_TH, max_t=MAX_T, r=SCAN_R):
    """지금 스캔 cur를 정답지 ref에 겹침 (점-선 ICP: 벽을 따라 미끄러지는 오차가 없음).
    반환 dict(x, y, th = 정답 자리 기준 지금 로봇 자세 (x 앞, y 왼쪽), inlier, rms, ok, why). 점은 로봇 좌표 (N, 2)"""
    A0 = trim(cur, r=r)
    B, BC, NB = ref if isinstance(ref, tuple) else prep(ref, r=r)
    if len(A0) < 30 or len(B) < 30:
        return {'ok': False, 'why': f'점이 모자람 (지금 {len(A0)}, 정답 {len(B)})'}
    x = np.array([0.0, 0.0, th0])         # tx, ty, th : 지금 점 -> 정답 좌표 (th0 = 처음 짐작한 각)
    m = d = None
    for d_max in SCHEDULE:
        c, s_ = math.cos(x[2]), math.sin(x[2])
        P = A0 @ np.array([[c, -s_], [s_, c]]).T + x[:2]
        d2 = ((P[:, None, :] - B[None, :, :]) ** 2).sum(-1)
        j = np.argmin(d2, axis=1)
        d = np.sqrt(d2[np.arange(len(P)), j])
        m = d < d_max
        if m.sum() < 20:
            return {'ok': False, 'why': f'겹치는 점이 모자람 ({int(m.sum())})'}
        p, q, n = P[m], BC[j[m]], NB[j[m]]
        r_ = ((p - q) * n).sum(1)
        J = np.stack([n[:, 0], n[:, 1], n[:, 1] * p[:, 0] - n[:, 0] * p[:, 1]], axis=1)
        dx = np.linalg.lstsq(J.T @ J + 1e-9 * np.eye(3), -J.T @ r_, rcond=None)[0]
        # 작은 회전 dth를 지금 변환 앞에 붙임: P' = Rd P + td
        cd, sd = math.cos(dx[2]), math.sin(dx[2])
        Rd = np.array([[cd, -sd], [sd, cd]])
        x[:2] = Rd @ x[:2] + dx[:2]
        x[2] = wrap(x[2] + dx[2])
    inl = float(m.mean())
    rms = float(np.sqrt(np.mean(r_ ** 2)))
    out = {'x': float(x[0]), 'y': float(x[1]), 'th': float(x[2]), 'inlier': inl, 'rms': rms, 'n': len(A0)}
    why = []
    if inl < MIN_INLIER:
        why.append(f'겹침 {inl * 100:.0f}% (사람 · 물건?)')
    if rms > MAX_RMS:
        why.append(f'오차 {rms * 1000:.1f} mm')
    if math.hypot(x[0], x[1]) > max_t or abs(x[2]) > max_th:
        why.append(f'너무 멀리 벗어남 ({x[0] * 100:+.1f}, {x[1] * 100:+.1f} cm, {math.degrees(x[2]):+.1f}°)')
    out['ok'] = not why
    out['why'] = ', '.join(why)
    return out
