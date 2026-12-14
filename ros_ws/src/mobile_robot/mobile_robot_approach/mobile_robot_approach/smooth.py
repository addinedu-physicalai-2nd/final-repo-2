"""다가가기를 부드럽게 만드는 계산. ROS 없음, 단위 테스트 가능.

예전에 뚝뚝 끊긴 이유와 고친 방법
1. 측정값이 흔들림 (YOLO 몸통 위치, 라이다 다리 점)        → 저역 필터(LowPass)로 거리·방향을 부드럽게
2. 사람이 살짝 좌우로 움직이면 바로 따라 틀었음             → 방향 데드밴드: 몇 도 안쪽 흔들림은 무시
3. 20°를 넘으면 '제자리 회전'으로 확 바뀌어 멈췄다 갔다 함  → 모드 전환 대신, 틀어진 만큼 전진 속도를 연속으로 줄임
4. 카메라나 라이다가 한 프레임 놓치면 바로 0                → 잠깐(hold) 동안은 마지막 추정값으로 계속 감 (속도는 줄여 가며)
5. 정지 거리 근처에서 멈췄다 갔다                          → 히스테리시스: 멈춘 뒤에는 조금 더 멀어져야 다시 출발
6. 속도가 한 번에 바뀜                                     → 가속도 제한(RateLimiter)으로 서서히 올리고 내림
"""
import math


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class LowPass:
    """1차 저역 필터. tau 초 정도의 시간 상수로 따라간다. 각도는 wrap 처리."""

    def __init__(self, tau, angle=False):
        self.tau, self.angle, self.y = tau, angle, None

    def reset(self):
        self.y = None

    def update(self, x, dt):
        if self.y is None:
            self.y = x
            return x
        a = dt / (self.tau + dt)
        d = x - self.y
        if self.angle:
            d = math.atan2(math.sin(d), math.cos(d))
        self.y += a * d
        return self.y


class RateLimiter:
    """출력 변화량 제한 (가속도 제한). 줄일 때는 더 빨리 줄일 수 있게 따로 둔다."""

    def __init__(self, up, down):
        self.up, self.down, self.y = up, down, 0.0

    def reset(self, y=0.0):
        self.y = y

    def update(self, target, dt):
        # 0 쪽으로 가는 건 '감속', 멀어지는 건 '가속'
        speeding_up = abs(target) > abs(self.y) and target * self.y >= 0
        lim = (self.up if speeding_up else self.down) * dt
        self.y += clamp(target - self.y, -lim, lim)
        return self.y


class SmoothFollower:
    """(거리, 방향) 측정 → 부드러운 (전진 속도, 회전 속도)."""

    def __init__(self, stop_dist=0.5, restart_margin=0.15, slow_dist=1.0,
                 max_lin=0.15, min_lin=0.05, max_ang=0.4, k_ang=1.2,
                 deadband_deg=4.0, full_stop_heading_deg=45.0,
                 tau_dist=0.25, tau_heading=0.3, hold=0.8,
                 lin_acc=0.25, lin_dec=0.5, ang_acc=1.0, ang_dec=2.0, block_dist=None):
        self.stop_dist, self.restart_margin, self.slow_dist = stop_dist, restart_margin, slow_dist
        # 앞 통로 장애물 정지 거리 (대상 사람은 clear 에서 빠져 있음). None 이면 예전처럼 stop_dist
        self.block_dist = stop_dist if block_dist is None else block_dist
        self.max_lin, self.min_lin, self.max_ang, self.k_ang = max_lin, min_lin, max_ang, k_ang
        self.deadband = math.radians(deadband_deg)
        self.full_stop_heading = math.radians(full_stop_heading_deg)
        self.f_dist, self.f_head = LowPass(tau_dist), LowPass(tau_heading, angle=True)
        self.hold = hold
        self.lin = RateLimiter(lin_acc, lin_dec)
        self.ang = RateLimiter(ang_acc, ang_dec)
        self.last_meas_t = None
        self.last_dist_t = None
        self.arrived = False

    def reset(self):
        self.f_dist.reset()
        self.f_head.reset()
        self.lin.reset()
        self.ang.reset()
        self.last_meas_t = None
        self.last_dist_t = None
        self.arrived = False

    def step(self, now, dt, dist=None, heading=None, clear=math.inf):
        """dist·heading: 이번 측정값 (없으면 None). heading 만 있고 dist 가 없으면 방향만 맞춤.
        반환 (lin, ang, 상태 문자열)."""
        if dist is not None:
            self.last_dist_t = now
        elif self.last_dist_t is not None and now - self.last_dist_t >= self.hold:
            self.f_dist.reset()                              # 라이다로 거리를 오래 못 잼: 거리 모름
            self.last_dist_t = None
        if heading is not None:
            self.last_meas_t = now
            h = self.f_head.update(heading, dt)
            d = self.f_dist.update(dist, dt) if dist is not None else self.f_dist.y
        elif self.last_meas_t is not None and now - self.last_meas_t < self.hold:
            h, d = self.f_head.y, self.f_dist.y            # 잠깐 놓침: 마지막 추정값으로 계속
        else:
            return self._out(0.0, 0.0, dt, 'NO_TARGET')
        coast = heading is None

        # 회전: 데드밴드 안이면 0, 밖이면 넘친 만큼만 (사람이 살짝 흔들려도 차체는 가만히)
        h_eff = math.copysign(max(0.0, abs(h) - self.deadband), h)
        ang = clamp(self.k_ang * h_eff, -self.max_ang, self.max_ang)

        if d is None:
            return self._out(0.0, ang, dt, f'TURN_ONLY {math.degrees(h):+.0f}°')

        # 정지 거리 히스테리시스
        gap = d - self.stop_dist
        if self.arrived and gap > self.restart_margin:
            self.arrived = False
        if not self.arrived and gap <= 0.0:
            self.arrived = True
        if self.arrived:
            return self._out(0.0, ang, dt, f'ARRIVED {d:.2f}m')

        # 전진: 거리에 따라 감속 × 틀어진 정도에 따라 연속 감속 (45° 이상이면 0 = 제자리 회전)
        slow_zone = max(self.slow_dist - self.stop_dist, 1e-3)
        lin = self.min_lin + (self.max_lin - self.min_lin) * clamp(gap / slow_zone, 0.0, 1.0)
        lin *= clamp(1.0 - abs(h) / self.full_stop_heading, 0.0, 1.0)
        if coast:
            lin *= 0.5                                       # 놓친 동안은 조심스럽게
        if clear < self.block_dist:
            self.lin.reset(0.0)                              # 앞에 물체: 가속도 제한 무시하고 즉시 정지
            return self._out(0.0, ang, dt, f'BLOCKED {d:.2f}m', hard=True)
        return self._out(lin, ang, dt, f'APPROACH {d:.2f}m {math.degrees(h):+.0f}°{" (hold)" if coast else ""}')

    def _out(self, lin, ang, dt, state, hard=False):
        lin = 0.0 if hard else self.lin.update(lin, dt)
        ang = self.ang.update(ang, dt)
        return lin, ang, state


class ApproachSession:
    """이리 와 한 번 = 한 번만 오기 (12-10 D78, 업계 방식: 도착 = 끝, 계속 따라오기는 따로 켜는 모드).
    켤 때 start(now), 스텝마다 update(now, 상태 종류, 회전 속도) → '' (계속) / 'arrived' / 'not_found' / 'lost'.
    - 도착: ARRIVED 에서 방향이 맞으면(회전 0 = 데드밴드 안) 또는 align_max 초 지나면 끝 (그동안 전진 없음, 제자리 회전만)
    - 처음부터 못 찾음: search_timeout 초 / 찾았다가 놓침: lost_timeout 초 → 끝"""

    SEEN = ('APPROACH', 'TURN_ONLY', 'ARRIVED', 'BLOCKED')

    def __init__(self, search_timeout=10.0, lost_timeout=3.0, align_max=2.0):
        self.search_timeout, self.lost_timeout, self.align_max = search_timeout, lost_timeout, align_max
        self.start(0.0)

    def start(self, now):
        self.t_enable, self.t_seen, self.t_arrive = now, None, None

    def update(self, now, kind, ang):
        if kind in self.SEEN:
            self.t_seen = now
        if kind == 'ARRIVED':
            if self.t_arrive is None:
                self.t_arrive = now
            if ang == 0.0 or now - self.t_arrive >= self.align_max:
                return 'arrived'
        else:
            self.t_arrive = None
        if kind == 'NO_TARGET':
            if self.t_seen is None and now - self.t_enable > self.search_timeout:
                return 'not_found'
            if self.t_seen is not None and now - self.t_seen > self.lost_timeout:
                return 'lost'
        return ''
