"""지도 겹치기 (ROS 없음, 12-16 밤). 점-선 ICP 를 '지역 지도'(수천 점)에 쓰려고 다시 씀.
scan_match.icp (도킹 칸용, 정답 900점·지금 400점·0.8 m) 를 지도에 그대로 쓰면 정답 점이 모자라 2~11 cm 틀림 (12-16 bag 시험).
여기: 지도 법선은 한 번만 계산 → 매번 자세 주변 r 안만 골라 씀, 2 cm 칸 평균, Huber 가중치 (사람·물건 점이 끌지 못하게).
bag 시험 (한 장, 남은 지도에 겹치기, 6장 이웃 뺌): 앞뒤·옆 대부분 2 cm 안, 방향 0.5° 안.
자세 (x, y, th) = 지도 좌표 안 로봇. 점은 로봇 기준 (x 앞, y 왼쪽).
"""
import math

import numpy as np

SCHED = (0.15,) * 4 + (0.08,) * 5 + (0.04,) * 6 + (0.025,) * 6   # 짝 지을 최대 거리 (점점 좁힘)
HUBER = 0.01


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def vox(P, cell=0.02):
    """cell 칸마다 평균"""
    P = np.asarray(P, float).reshape(-1, 2)
    if len(P) == 0:
        return P
    k = np.floor(P / cell).astype(np.int64)
    _, inv = np.unique(k, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    c = np.bincount(inv)
    return np.stack([np.bincount(inv, P[:, 0]) / c, np.bincount(inv, P[:, 1]) / c], axis=1)


class MapRef:
    """지도 점 + 점마다 작은 벽 조각 (중심, 법선). 처음 한 번만 계산."""

    def __init__(self, pts, cell=0.02, k=10):
        B = vox(pts, cell)
        N = np.zeros_like(B)
        Cn = np.zeros_like(B)
        for i0 in range(0, len(B), 400):
            d2 = ((B[i0:i0 + 400, None, :] - B[None, :, :]) ** 2).sum(-1)
            idx = np.argpartition(d2, min(k, len(B) - 1), axis=1)[:, :k]
            for j, ii in enumerate(idx):
                nb = B[ii]
                c = nb.mean(0)
                q = nb - c
                _, v = np.linalg.eigh(q.T @ q)
                N[i0 + j] = v[:, 0]
                Cn[i0 + j] = c
        self.B, self.C, self.N = B, Cn, N

    def crop(self, center, r):
        m = np.hypot(self.B[:, 0] - center[0], self.B[:, 1] - center[1]) < r
        return self.B[m], self.C[m], self.N[m]


def icp(cur, ref, guess, r=3.0, nmax=450, sched=SCHED):
    """지금 점 cur (로봇 기준) 을 지도 ref(MapRef) 에 겹침, 짐작 guess (지도 안 로봇 자세) 에서 시작.
    반환 dict(pose, inlier = 2.5 cm 안 짝 비율, rms m, n) 또는 None (점 모자람)"""
    A = np.asarray(cur, float).reshape(-1, 2)
    A = vox(A[np.hypot(A[:, 0], A[:, 1]) < r])
    if len(A) > nmax:
        A = A[np.linspace(0, len(A) - 1, nmax).astype(int)]
    B, BC, NB = ref.crop(guess[:2], r + 0.5)
    if len(A) < 30 or len(B) < 30:
        return None
    x = np.array(guess, float)
    d = r_ = None
    for dm in sched:
        P = A @ rot(x[2]).T + x[:2]
        d2 = ((P[:, None, :] - B[None, :, :]) ** 2).sum(-1)
        j = np.argmin(d2, axis=1)
        d = np.sqrt(d2[np.arange(len(P)), j])
        m = d < dm
        if m.sum() < 20:
            return None
        p, q, n = P[m], BC[j[m]], NB[j[m]]
        r_ = ((p - q) * n).sum(1)
        w = np.where(np.abs(r_) < HUBER, 1.0, HUBER / np.maximum(np.abs(r_), 1e-9))
        J = np.stack([n[:, 0], n[:, 1], n[:, 1] * p[:, 0] - n[:, 0] * p[:, 1]], axis=1)
        dx = np.linalg.solve((J * w[:, None]).T @ J + 1e-9 * np.eye(3), -(J * w[:, None]).T @ r_)
        x[:2] = rot(dx[2]) @ x[:2] + dx[:2]
        x[2] = wrap(x[2] + dx[2])
    good = np.abs(r_) < 0.05
    # 겹침 비율 = 벽 조각까지 점-선 거리 1.5 cm 안 (칸 대표점까지 거리로 세면 잡음 1 cm 에도 정답 자리에서 0.5 — 검토 12-16)
    P = A @ rot(x[2]).T + x[:2]
    d2 = ((P[:, None, :] - B[None, :, :]) ** 2).sum(-1)
    j = np.argmin(d2, axis=1)
    dd = np.sqrt(d2[np.arange(len(P)), j])
    ra = np.abs(((P - BC[j]) * NB[j]).sum(1))
    inl = float(((dd < 0.06) & (ra < 0.015)).mean())
    return {'pose': (float(x[0]), float(x[1]), float(x[2])), 'inlier': inl,
            'rms': float(np.sqrt(np.mean(r_[good] ** 2))) if good.any() else 1.0, 'n': int(len(A))}


def locate(cur, ref, guess, r=3.0, rounds=2):
    """icp 를 rounds 번 (앞 결과에서 다시): 짐작이 몇 도 틀려도 끝까지 모이게 (bag 시험: 한 번이면 2° 남는 때 있음)"""
    out = None
    g = guess
    for _ in range(rounds):
        o = icp(cur, ref, g, r=r)
        if o is None:
            return out
        out, g = o, o['pose']
    return out


def coarse(cur, ref, guess, xy=0.4, xy_step=0.05, th=math.radians(20), th_step=math.radians(2.0), r=3.0, cell=0.04):
    """대충 놓은 시작 자리: 격자 탐색 (지금 점이 지도 칸에 들어가는 비율이 가장 큰 자세) → 반환 (자세, 점수 0~1)"""
    A = vox(np.asarray(cur, float).reshape(-1, 2), 0.04)
    A = A[np.hypot(A[:, 0], A[:, 1]) < r]
    if len(A) > 250:
        A = A[np.linspace(0, len(A) - 1, 250).astype(int)]
    B, _, _ = ref.crop(guess[:2], r + xy + 0.5)
    occ = set()
    kb = np.floor(B / cell).astype(np.int64)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            occ.update(map(tuple, kb + np.array([dx, dy])))
    best, bs = tuple(guess), -1.0
    offs = np.arange(-xy, xy + 1e-9, xy_step)
    for t in np.arange(-th, th + 1e-9, th_step) + guess[2]:
        R = A @ rot(t).T
        for ox in offs:
            for oy in offs:
                k = np.floor((R + np.array([guess[0] + ox, guess[1] + oy])) / cell).astype(np.int64)
                sc = sum(1 for q in map(tuple, k) if q in occ) / max(1, len(k))
                if sc > bs:
                    bs, best = sc, (float(guess[0] + ox), float(guess[1] + oy), wrap(float(t)))
    return best, bs
