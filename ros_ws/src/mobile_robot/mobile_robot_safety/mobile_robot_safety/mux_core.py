"""바퀴 중재 판단 로직 (ROS 없음, 단위 테스트 가능). 실제 중재는 표준 twist_mux 가 한다.

여기 있는 것
1) arm_locks(): 팔 상태 문자열 → 잠금 두 개 (팔 움직임, 팔 작업 중)
2) Mux: twist_mux 와 **같은 규칙**을 그대로 흉내 내는 '보고 전용' 계산. wheel_guard 가 이걸로
   "지금 누가 통과 중이고 누가 무엇 때문에 막혔는지"를 알린다 (twist_mux 에는 그런 토픽이 없음).
   설정은 twist_mux 와 같은 yaml(config/twist_mux.yaml)을 읽는다 → 숫자가 한 곳에만 있음.

twist_mux 규칙 (Jazzy 4.5 소스 확인, topic_handle.hpp)
- 입력: 마지막 메시지가 timeout 보다 오래되면 만료. 처음부터 안 온 입력도 만료.
- 잠금: (timeout > 0 이고 만료) 또는 data == true 이면 잠김 → **보내는 쪽이 죽으면 잠김**(안전 쪽).
- 잠긴 잠금 중 가장 높은 우선순위 P 보다 **작은** 우선순위 입력을 막음 (같으면 통과).
- 남은 입력 중 우선순위가 가장 높은 것 하나만 통과.
- twist_mux 는 잠기거나 끊겨도 0 을 보내지 않는다 → wheel_guard 가 brake 입력(255)으로 0 을 잠깐 보냄.
"""
from dataclasses import dataclass, field

# 팔 상태 (arm_bridge /arm/state)
ARM_MOVING = ('moving_support', 'moving_done', 'moving_run', 'moving_policy', 'tracking')   # 팔이 실제로 움직이는 중 → 바퀴 전부 막음
ARM_BUSY = ARM_MOVING + ('supporting', 'holding', 'stopped', 'error', 'offline')   # 작업 중 → 다가가기·Nav2 막음
ARM_FREE = ('idle',)


def arm_locks(state, fresh, use_arm=True):
    """(팔 움직임 잠금, 팔 작업 잠금).

    - /arm/state 가 끊김(fresh=False): use_arm 이면 둘 다 잠금 (예전 mux 는 2초 뒤 잠금을 풀었음 = 위험 쪽).
      use_arm=False(arm:=false 실행, 팔 노드 없음)면 잠그지 않음.
    - 상태가 들어오면 use_arm 과 상관없이 규칙대로 (팔을 켜 놓고 실수로 arm:=false 로 실행해도 막힘).
    - 모르는 상태 문자열은 '움직임'으로 (안전 쪽).
    - offline(팔 서버 연결 안 됨)은 작업 중으로: 다가가기·Nav2 만 막고 수동·임무는 통과.
    """
    if not fresh:
        return (True, True) if use_arm else (False, False)
    if state in ARM_FREE:
        return False, False
    if state in ARM_BUSY and state not in ARM_MOVING:
        return False, True
    return True, True


@dataclass
class Entry:
    name: str
    priority: int
    timeout: float
    topic: str = ''
    last_t: float = field(default=-1e9)
    data: bool = False          # 잠금만 씀

    def expired(self, now):
        return self.timeout > 0 and now - self.last_t > self.timeout


def load_config(cfg):
    """twist_mux yaml(dict) → (입력 목록, 잠금 목록). yaml 은 {노드이름: {ros__parameters: {topics:…, locks:…}}}."""
    params = next(iter(cfg.values()))['ros__parameters']

    def entries(key):
        out = [Entry(n, int(v['priority']), float(v['timeout']), v['topic'])
               for n, v in (params.get(key) or {}).items()]
        return sorted(out, key=lambda e: -e.priority)
    return entries('topics'), entries('locks'), params


class Mux:
    """twist_mux 와 같은 선택 규칙. select() → (통과 중인 입력, 막힌 이유 'lock(입력,…)', 막힌 입력 목록)."""

    def __init__(self, sources, locks):
        self.sources = {s.name: s for s in sources}
        self.locks = {lk.name: lk for lk in locks}

    def feed(self, name, now):
        self.sources[name].last_t = now

    def set_lock(self, name, on, now):
        lk = self.locks[name]
        lk.data, lk.last_t = bool(on), now

    def active_locks(self, now):
        return [lk for lk in self.locks.values() if lk.data or lk.expired(now)]

    def select(self, now):
        live = [s for s in self.sources.values() if not s.expired(now)]
        locked = self.active_locks(now)
        top = max(locked, key=lambda lk: lk.priority, default=None)   # 같은 우선순위면 yaml 앞쪽(멈춤)
        lock_p = top.priority if top else 0
        blocked = [s.name for s in live if s.priority < lock_p]
        ok = [s for s in live if s.priority >= lock_p]
        best = max(ok, key=lambda s: s.priority, default=None)
        reason = ''
        if top is not None:
            reason = top.name + ('(' + ','.join(blocked) + ')' if blocked else '')
        return (best.name if best else None), reason, blocked


KO = {'stop_lock': '멈춤 잠금', 'arm_moving': '팔이 움직이는 중', 'arm_lock': '팔 작업 중'}


def blocked_text(reason, moving=None):
    """'arm_moving(mission)' → '바퀴 막힘: mission ← 팔이 움직이는 중'. 막힌 입력이 없으면 ''.
    moving(이름 집합)을 주면 그 안의 입력만 알림: 정지(0) 명령이 막힌 건 알리지 않음
    (2026-12-02 실기: 가져와줘 시작 때 꺼지는 다가가기가 보낸 0 이 '바퀴 막힘'으로 떠서 헷갈림)."""
    if '(' not in reason:
        return ''
    why, who = reason.rstrip(')').split('(', 1)
    if moving is not None:
        who = ','.join(w for w in who.split(',') if w in moving)
        if not who:
            return ''
    return f'바퀴 막힘: {who} ← {KO.get(why, why)}'


class Brake:
    """잠금이 걸려 '방금까지 통과하던 입력'이 막히는 순간에만 0 을 잠깐 보낸다 (dur 초).
    작업 잠금(60)이 걸려도 그때 통과 중이던 게 임무·수동이면 안 막히므로 브레이크도 안 건다."""

    def __init__(self, dur=0.25, name='brake'):
        self.dur, self.name = dur, name
        self.prev = None
        self.until = -1e9

    def step(self, now, active, blocked):
        if self.prev not in (None, self.name) and self.prev in blocked:
            self.until = now + self.dur
        self.prev = active
        return now < self.until
