"""손 위치 따라 건네기: 계산만 (ROS·팔 없음, 테스트 쉽게).

나눈 역할 (팔을 뻗은 채로는 바퀴를 움직이지 않는다)
  좌우: 바퀴로 제자리 회전 → 손이 화면에서 그리퍼 열(u_ref)에 오게
  높이: 팔. give_setup 으로 정한 위·아래 두 자세를 손목 높이(v)에 맞게 직선으로 섞음. pan 은 그대로
  거리: 어깨 폭(픽셀)을 보정 때와 비교 → 많이 다르면 "가까이/뒤로"
  손: 팔 자세로 '내민 손'을 고르고(reach_score), 고른 손(왼/오른)만 끝까지 따라감

보정 파일 ~/give_grid.json (give_setup 이 만듦)
  {"u_ref": 위 끝에서 손목 가로 위치(몸 돌리기 기준), "sh_w": 그때 어깨 폭,
   "points": [{"i": 1, "v": 위 끝 손목 y}, {"i": 2, "v": 아래 끝 손목 y}]}   ← give_grid 의 1·2번 자세와 짝
"""
import json
import math
import os
import statistics

CALIB_FILE = os.path.expanduser('~/give_grid.json')
MIN_CONF = 0.5
REACH_MIN = -0.2     # 이보다 높아야 '내민 손' (내린 손 ≈ -0.5 ~ -1, 내민 손 ≈ 0 ~ +0.6, 2026-12-01 녹화 4회)
REACH_MARGIN = 0.3   # 두 손 다 내밀었으면 이만큼 더 높은 손으로
# 몸 기준 띠 (사람이 받기 편한 높이): 손목 높이를 어깨 0 ~ 엉덩이 1 로 잰 값 r 을 이 범위로 자름.
# 원시 화면 y 끼리 비교하지 않는 이유: 아래에서 올려다보는 카메라라 앞으로 뻗은 손은 실제보다 높게 보임
# → 위쪽은 넉넉히(-0.5). 값은 녹화(r)를 보고 맞춘다. 어깨·엉덩이가 안 보이면 띠 없이 팔 한계만.
BAND_LO, BAND_HI = -0.5, 1.0


def load_calib(path=CALIB_FILE):
    """give_setup 이 저장한 ~/give_grid.json (없거나 깨졌으면 None)."""
    try:
        with open(path) as f:
            c = json.load(f)
        if c.get('points') and 'u_ref' in c:
            return c
    except (OSError, ValueError, AttributeError):
        pass
    return None


def biggest(msg):
    people = (msg or {}).get('people') or []
    return max(people, key=lambda x: (x['box'][2] - x['box'][0]) * (x['box'][3] - x['box'][1])) if people else None


def reach_score(p, side, min_conf=MIN_CONF):
    """그 손이 '내민 손'인 정도. 어깨·팔꿈치·손목 중 하나라도 신뢰도가 낮으면 None.
    = 손목이 팔꿈치보다 얼마나 위에 있나(위팔 길이로 나눔: 거리와 무관) + 아래팔이 카메라(로봇) 쪽을 향해 짧아 보이는 정도.
    내린 손: 손목이 팔꿈치 바로 아래 → 약 -1. 로봇 쪽으로 내민 손: 손목 ≈ 팔꿈치 높이 이상, 아래팔이 짧게 보임 → 0 이상."""
    sh, el, wr = p.get(side + 's'), p.get(side + 'e'), p.get(side + 'w')
    if not (sh and el and wr) or min(sh[2], el[2], wr[2]) < min_conf:
        return None
    upper = math.hypot(el[0] - sh[0], el[1] - sh[1]) or 1.0
    lift = (el[1] - wr[1]) / upper
    fore = math.hypot(wr[0] - el[0], wr[1] - el[1]) / upper
    return lift + 0.5 * (1 - min(1.0, fore))


def forearm_score(p, side, min_conf=MIN_CONF):
    """어깨가 안 보일 때 대신 쓰는 점수: 아래팔이 위로 향한 정도 (−1 늘어뜨림 ~ +1 위로).
    건넴 거리(1 m)에 서면 아래 카메라 화면 위로 어깨가 잘린다 (2026-12-02 실기: 어깨 y 0~32, 신뢰도 0.03~0.48).
    녹화 확인: 내민 손 +0.4~+1.0, 내린 손 −0.8~−1.0 (Lenovo 비교 녹화 2회 + 12-02 실기). 팔꿈치·손목이 안 보이면 None."""
    el, wr = p.get(side + 'e'), p.get(side + 'w')
    if not (el and wr) or min(el[2], wr[2]) < min_conf:
        return None
    return (el[1] - wr[1]) / (math.hypot(wr[0] - el[0], wr[1] - el[1]) or 1.0)


def side_score(p, side, min_conf=MIN_CONF):
    """내민 정도: 어깨가 보이면 reach_score, 어깨만 안 보이면 forearm_score."""
    s = reach_score(p, side, min_conf)
    sh = p.get(side + 's')
    if s is None and (not sh or sh[2] < min_conf):
        s = forearm_score(p, side, min_conf)
    return s


def body_cut(p, min_conf=MIN_CONF, top=40):
    """몸 위쪽이 화면 위로 잘렸나: 어깨가 둘 다 안 보이는데 팔꿈치나 엉덩이는 보임 (→ '한 걸음 물러나 주세요')."""
    sh = [p.get(k) for k in ('ls', 'rs')]
    if any(s and s[2] >= min_conf and s[1] > top for s in sh):
        return False
    return any(p.get(k) and p[k][2] >= min_conf for k in ('le', 're', 'lh', 'rh'))


def torso_u(p, min_conf=MIN_CONF):
    """몸 가운데 화면 x (어깨·엉덩이 중 보이는 점 평균, 없으면 박스 가운데)."""
    us = [p[k][0] for k in ('ls', 'rs', 'lh', 'rh') if p.get(k) and p[k][2] >= min_conf]
    return sum(us) / len(us) if us else (p['box'][0] + p['box'][2]) / 2


def reaching_side(p, min_conf=MIN_CONF):
    """두 손 중 내민 손 'l'/'r' (확실할 때만), 아니면 None. 어깨가 잘렸으면 아래팔 기울기로 판단."""
    sc = {sd: side_score(p, sd, min_conf) for sd in ('l', 'r')}
    ok = {sd: v for sd, v in sc.items() if v is not None and v > REACH_MIN}
    if not ok:
        return None
    best = max(ok, key=ok.get)
    other = sc['r' if best == 'l' else 'l']
    return best if other is None or ok[best] - other >= REACH_MARGIN else None


def body_band(p, v, min_conf=MIN_CONF, lo=None, hi=None):
    """손목 y 를 그 사람의 어깨~엉덩이 기준 띠 안으로 → (자른 v, r). 어깨·엉덩이가 안 보이면 (v, None)."""
    lo = BAND_LO if lo is None else lo
    hi = BAND_HI if hi is None else hi
    sh = [p[k][1] for k in ('ls', 'rs') if k in p and p[k][2] >= min_conf]
    hp = [p[k][1] for k in ('lh', 'rh') if k in p and p[k][2] >= min_conf]
    if not sh or not hp:
        return v, None
    s_v, h_v = sum(sh) / len(sh), sum(hp) / len(hp)
    span = h_v - s_v
    if span < 20:                                  # 몸이 너무 작게/눕게 보이면 판단 안 함
        return v, None
    r = (v - s_v) / span
    rc = min(hi, max(lo, r))
    return s_v + rc * span, r


def offered_hand(msg, ref_uv, min_conf=MIN_CONF, side=None):
    """/person/wrists 한 프레임 → 건네받으려는 손 {'u','v'(몸 기준 띠로 자름),'v_raw','r','sh_w','id','side'} 또는 None.
    가장 가까운 사람 = 박스가 가장 큰 사람. side 가 없으면 그 사람의 손목 중 그리퍼(ref_uv)에 더 가까운 쪽 (고르기는 reaching_side).
    side('l'/'r')를 주면 그 손만 (한 번 고른 손을 끝까지: 왼손·오른손을 오가며 y 가 튀지 않게).
    손목 키포인트를 그대로 쓴다 (보정과 실행이 같은 점을 쓰면 손목-손바닥 차이는 보정에 흡수됨)."""
    p = biggest(msg)
    if p is None:
        return None
    best = None
    for sd in ((side,) if side else ('l', 'r')):
        if p[sd + 'w'][2] < min_conf:
            continue
        u, v = p[sd + 'w'][0], p[sd + 'w'][1]
        d = math.hypot(u - ref_uv[0], v - ref_uv[1])
        if best is None or d < best[0]:
            best = (d, u, v, sd)
    if best is None:
        return None
    sh_w = None
    if p['ls'][2] >= min_conf and p['rs'][2] >= min_conf:
        sh_w = abs(p['ls'][0] - p['rs'][0])
    v_band, r = body_band(p, best[2], min_conf)
    return {'u': best[1], 'v': v_band, 'v_raw': best[2], 'r': r, 'sh_w': sh_w, 'id': p['id'], 'side': best[3]}


class OneEuro:
    """One Euro 필터 (Casiez 2012, 사람 손·자세 추적에 흔히 씀): 손이 가만있으면 강하게 걸러 떨림을 없애고,
    빨리 움직이면 덜 걸러 늦지 않게. min_cutoff 낮을수록 가만있을 때 매끄럽고, beta 클수록 움직일 때 빨리 따라감."""

    def __init__(self, min_cutoff=0.5, beta=0.01, d_cutoff=1.0):   # 15fps 손목 ±12px 떨림 → 1/3, 빠른 이동 지연 ≈9px
        self.mc, self.beta, self.dc = min_cutoff, beta, d_cutoff
        self.x = self.dx = self.t = None

    @staticmethod
    def _a(cutoff, dt):
        r = 2 * math.pi * cutoff * dt
        return r / (r + 1)

    def reset(self):
        self.x = self.dx = self.t = None

    def __call__(self, t, x):
        if self.x is None or t <= self.t:
            self.x, self.dx, self.t = x, 0.0, t
            return x
        dt = t - self.t
        dx = (x - self.x) / dt
        self.dx += self._a(self.dc, dt) * (dx - self.dx)
        cutoff = self.mc + self.beta * abs(self.dx)
        self.x += self._a(cutoff, dt) * (x - self.x)
        self.t = t
        return self.x


class JumpGate:
    """한 프레임만 확 튄 값(다른 사람·잘못 잡은 손목)은 버림. 같은 쪽으로 n 프레임 이어지면 진짜로 봄."""

    def __init__(self, max_jump=60.0, n=3):
        self.max_jump, self.n, self.last, self.pending = max_jump, n, None, []

    def reset(self):
        self.last, self.pending = None, []

    def __call__(self, v):
        if self.last is None or abs(v - self.last) <= self.max_jump:
            self.last, self.pending = v, []
            return v
        self.pending.append(v)
        if len(self.pending) >= self.n and max(self.pending) - min(self.pending) <= self.max_jump:
            self.last, self.pending = v, []
            return v
        return None


class HandFilter:
    """최근 window 초 손 위치. 그 시간을 거의 다 덮을 만큼(80%) 모이고, 흔들림(중앙값 절대편차)이 tol px 안이면 안정.
    개수가 아니라 '시간'으로 본다: 카메라가 초당 3장으로 떨어져도 판단이 된다 (2026-12-01: 5장/0.6초 조건이 저fps 에서 영영 안 됨)."""

    def __init__(self, window=0.6, tol=20.0, min_n=3):
        self.window, self.tol, self.min_n = window, tol, min_n
        self.buf = []

    def add(self, t, u, v):
        self.buf.append((t, u, v))
        self.buf = [b for b in self.buf if t - b[0] <= self.window + 0.25]   # 조금 넉넉히 (저fps 에서 덮는 시간 판단용)

    def clear(self):
        self.buf = []

    def median(self):
        if not self.buf:
            return None
        return (statistics.median(b[1] for b in self.buf), statistics.median(b[2] for b in self.buf))

    def stable(self):
        """안정이면 (u, v) 중앙값, 아니면 None."""
        if len(self.buf) < self.min_n or self.buf[-1][0] - self.buf[0][0] < 0.8 * self.window:
            return None
        mu, mv = self.median()
        mad = max(statistics.median(abs(b[1] - mu) for b in self.buf),
                  statistics.median(abs(b[2] - mv) for b in self.buf))
        return (mu, mv) if mad <= self.tol else None


def yaw_error_deg(u, u_ref, width, hfov_deg):
    """손이 그리퍼 열보다 오른쪽(+)이면 양수 → 로봇은 오른쪽(시계 방향, -z)으로 돌아야 함."""
    return (u - u_ref) / width * hfov_deg


def grid_by_v(calib, grid_q):
    """보정점과 give_grid 자세 짝: [(v, q)] 를 v 오름차순 (화면 위 = 높은 손 먼저)."""
    out = []
    for p in calib['points']:
        i = p['i'] - 1
        if 0 <= i < len(grid_q):
            out.append((p['v'], grid_q[i]))
    return sorted(out, key=lambda x: x[0])


def blend_height(v, pairs):
    """손 높이 v 에 맞는 자세: 이웃한 두 자세를 선형으로 섞음. 범위 밖이면 끝 자세 (그 밖으로는 안 감)."""
    if not pairs:
        return None
    if v <= pairs[0][0]:
        return dict(pairs[0][1])
    if v >= pairs[-1][0]:
        return dict(pairs[-1][1])
    for (v0, q0), (v1, q1) in zip(pairs, pairs[1:]):
        if v0 <= v <= v1:
            s = (v - v0) / (v1 - v0) if v1 > v0 else 0.0
            return {m: q0[m] + (q1[m] - q0[m]) * s for m in q0}
    return dict(pairs[-1][1])


def monotonic_points(pts):
    """[(f, v)] (f: 팔 위 0 → 아래 1 순서) → 손 y 가 아래로 갈수록 커지는 점만 남김 (뒤집힌 점은 버림, 테스트 가능)."""
    out = []
    for f, v in sorted(pts):
        if v is None:
            continue
        if not out or v > out[-1][1] + 5:          # 5px 이상 커져야 (같은 높이로 두 번 = 의미 없음)
            out.append((f, v))
    return out
