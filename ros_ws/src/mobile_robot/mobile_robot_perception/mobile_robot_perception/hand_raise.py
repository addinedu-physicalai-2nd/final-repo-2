"""손 든 사람 판단 로직. 카메라·YOLO·ROS와 무관한 순수 계산만 둔다 (테스트 쉽게).

COCO 키포인트 번호: 5/6 어깨, 7/8 팔꿈치, 9/10 손목, 11/12 골반 (왼/오른)
"""
import collections
import math

L_SH, R_SH, L_EL, R_EL, L_WR, R_WR, L_HIP, R_HIP = 5, 6, 7, 8, 9, 10, 11, 12
ELBOW_GAIN = 2.0   # 팔꿈치는 손목보다 어깨에 가까워서, 같은 '든 정도'를 맞추려고 두 배로 본다


def body_scale(kp, conf, box_h, min_conf=0.5):
    """사람 크기 기준(픽셀). 어깨 너비를 쓰되, 옆으로 서서 어깨가 좁아 보이면 박스 높이로 보정."""
    floor = 0.12 * box_h
    if conf[L_SH] >= min_conf and conf[R_SH] >= min_conf:
        w = math.dist(kp[L_SH], kp[R_SH])
        return max(w, floor)
    return floor


def raise_score(kp, conf, box_h, min_conf=0.5):
    """손목이 같은 쪽 어깨보다 얼마나 위에 있는지, 어깨 너비 단위로. 양팔 중 큰 값. 판단 불가면 None.

    0    : 손목이 어깨 높이
    0.3  : 얼굴 옆까지 가볍게 든 정도 (기본 기준)
    1.0+ : 머리 위로 쭉 든 정도

    음성 명령("핑키야, 이리 와") 뒤에만 대상을 고르기 때문에, 머리 긁기 같은 동작이
    가끔 걸려도 괜찮다고 보고 기준을 낮게 잡았다. 자연스럽게 손을 드는 게 더 중요하다.

    손목이 화면 위로 잘려 안 보이면(로봇에 가까이 서서 손을 높이 들었을 때) 팔꿈치로 대신 본다:
    팔꿈치가 어깨보다 위면 손을 든 것. 팔꿈치 점수는 ELBOW_GAIN 배.
    """
    scale = body_scale(kp, conf, box_h, min_conf)
    best = None
    for sh, el, wr in ((L_SH, L_EL, L_WR), (R_SH, R_EL, R_WR)):
        if conf[sh] < min_conf:
            continue
        if conf[wr] >= min_conf:
            sc = (kp[sh][1] - kp[wr][1]) / scale     # 이미지 y는 아래로 갈수록 커짐
        elif conf[el] >= min_conf:
            sc = ELBOW_GAIN * (kp[sh][1] - kp[el][1]) / scale
        else:
            continue
        best = sc if best is None else max(best, sc)
    return best


class RaiseTracker:
    """사람(추적 ID)별로 최근 window초 동안 손을 든 비율을 보고 확정한다.

    한 번 정한 대상은 손을 내려도 화면에서 사라지기 전까지 유지한다 (따라가기용).
    """

    def __init__(self, window=1.0, ratio=0.7, min_frames=5, lost_timeout=2.0):
        self.window = window
        self.ratio = ratio
        self.min_frames = min_frames
        self.lost_timeout = lost_timeout
        self.hist = {}
        self.last_seen = {}
        self.target = None

    def update(self, people, now, allow_new=True):
        """people: [(track_id, raised: bool)]. 반환: (확정된 ID 집합, 대상 ID 또는 None)

        allow_new=False 이면 새 대상을 고르지 않는다 (음성 명령 전에는 아무도 안 따라감).
        """
        for pid, raised in people:
            h = self.hist.setdefault(pid, collections.deque())
            h.append((now, raised))
            while h and now - h[0][0] > self.window:
                h.popleft()
            self.last_seen[pid] = now

        for pid in [p for p, t in self.last_seen.items() if now - t > self.lost_timeout]:
            self.last_seen.pop(pid)
            self.hist.pop(pid, None)

        confirmed = {}
        for pid, h in self.hist.items():
            if self.last_seen.get(pid) != now or len(h) < self.min_frames:
                continue
            r = sum(v for _, v in h) / len(h)
            if r >= self.ratio:
                confirmed[pid] = r

        if self.target is not None and self.target not in self.last_seen:
            self.target = None
        if self.target is None and confirmed and allow_new:
            self.target = max(confirmed, key=confirmed.get)
        return set(confirmed), self.target

    def ratio_of(self, pid):
        h = self.hist.get(pid)
        return sum(v for _, v in h) / len(h) if h else 0.0

    def reset(self):
        self.target = None


def torso_x(kp, conf, box, min_conf=0.5):
    """몸통 중심의 화면 x. 어깨·골반 키포인트 평균. 박스 중심은 든 팔 때문에 한쪽으로 쏠릴 수 있다."""
    xs = [kp[i][0] for i in (L_SH, R_SH, L_HIP, R_HIP) if conf[i] >= min_conf]
    if xs:
        return sum(xs) / len(xs)
    return (box[0] + box[2]) / 2


def bearing_deg(cx, img_w, hfov_deg):
    """화면 x 위치 → 로봇 기준 방향(도). 왼쪽이 +, 오른쪽이 − (ROS 관례)."""
    fx = (img_w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return math.degrees(math.atan2(img_w / 2 - cx, fx))
