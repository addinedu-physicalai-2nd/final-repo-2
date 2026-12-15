"""바퀴 중재 (twist_mux + wheel_guard): 실제 설정 파일 config/twist_mux.yaml 로 규칙을 시험한다.

wheel_guard 의 Mux 는 twist_mux 를 흉내 내는 '보고 전용'이라, 여기서 확인하는 것은
(1) 설정 숫자가 의도대로인지 (2) 팔 상태 → 잠금 (3) 브레이크가 필요할 때만 걸리는지.
"""
import os

import yaml

from mobile_robot_safety.mux_core import ARM_MOVING, Brake, Mux, arm_locks, blocked_text, load_config

CFG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_safety', 'config', 'twist_mux.yaml')


def mux(now=0.0, stop=False, moving=False, busy=False):
    with open(CFG) as f:
        src, locks, _ = load_config(yaml.safe_load(f))
    m = Mux(src, locks)
    set_locks(m, now, stop, moving, busy)
    return m


def set_locks(m, now, stop=False, moving=False, busy=False):
    m.set_lock('stop_lock', stop, now)
    m.set_lock('arm_moving', moving, now)
    m.set_lock('arm_lock', busy, now)


def test_config_matches_plan():
    with open(CFG) as f:
        src, locks, params = load_config(yaml.safe_load(f))
    assert params['use_stamped'] is False                      # 빅핑키는 Twist
    pr = {e.name: e.priority for e in src + locks}
    assert pr == {'brake': 255, 'teleop': 100, 'mission': 80, 'dock': 55, 'follow': 50, 'nav': 10,
                  'stop_lock': 255, 'arm_moving': 255, 'arm_lock': 60}
    assert all(e.timeout > 0 for e in locks)                   # 잠금 보내는 쪽이 죽으면 잠김
    assert all(e.priority < 255 for e in src if e.name != 'brake')   # 255 는 brake 전용


def test_priority_and_timeout():
    m = mux()
    m.feed('follow', 0.0)
    m.feed('mission', 0.0)
    assert m.select(0.1)[0] == 'mission'
    assert m.select(0.6)[0] is None                            # 0.5초 지나면 만료


def test_arm_busy_blocks_only_follow_and_nav():
    m = mux(busy=True)                                         # 공구 들고 서 있음: 임무는 돌기·거리 맞추기 가능
    for n in ('mission', 'follow', 'nav', 'teleop'):
        m.feed(n, 0.0)
    who, why, blocked = m.select(0.1)
    assert who == 'teleop' and sorted(blocked) == ['follow', 'nav'] and why.startswith('arm_lock(')
    m.sources['teleop'].last_t = m.sources['mission'].last_t = -10
    assert m.select(0.1)[0] is None
    assert blocked_text(m.select(0.1)[1]) == '바퀴 막힘: follow,nav ← 팔 작업 중'


def test_arm_moving_and_stop_block_everything_but_brake():
    m = mux(moving=True)
    m.feed('teleop', 0.0)
    m.feed('mission', 0.0)
    who, why, _ = m.select(0.1)
    assert who is None and why == 'arm_moving(teleop,mission)'
    m.feed('brake', 0.0)
    assert m.select(0.1)[0] == 'brake'                         # brake(255)는 안 막힘
    m2 = mux(stop=True, moving=True)
    m2.feed('mission', 0.0)
    assert m2.select(0.1)[1] == 'stop_lock(mission)'           # 같은 255 면 멈춤을 이유로


def test_lock_publisher_dead_means_locked():
    m = mux(now=0.0)                                           # 잠금 전부 false
    m.feed('mission', 0.6)
    assert m.select(0.6)[0] is None                            # 0.5초 넘게 잠금이 안 옴 → 잠김 (twist_mux 와 같음)
    set_locks(m, 0.6)
    assert m.select(0.6)[0] == 'mission'


def test_never_received_lock_is_locked():
    with open(CFG) as f:
        src, locks, _ = load_config(yaml.safe_load(f))
    m = Mux(src, locks)
    m.feed('teleop', 0.0)
    assert m.select(0.0)[0] is None


def test_arm_state_to_locks():
    assert arm_locks('idle', True) == (False, False)
    for s in ARM_MOVING:
        assert arm_locks(s, True) == (True, True)
    for s in ('holding', 'supporting', 'stopped', 'error', 'offline'):
        assert arm_locks(s, True) == (False, True)             # offline: 다가가기·Nav2 만 막음
    assert arm_locks('뭔가_새_상태', True) == (True, True)       # 모르는 상태 = 움직임 (안전 쪽)
    assert arm_locks('idle', False) == (True, True)            # 예전 약점: 끊기면 풀었음 → 이제 잠금
    assert arm_locks('', False, use_arm=False) == (False, False)   # arm:=false (팔 노드 없음)
    assert arm_locks('moving_run', True, use_arm=False) == (True, True)   # arm:=false 라도 팔 상태가 오면 규칙대로


def test_brake_only_when_active_input_gets_locked():
    b = Brake(dur=0.25)
    assert not b.step(0.0, 'mission', [])
    assert b.step(0.05, None, ['mission'])                     # 통과하던 임무가 잠금에 막힘 → 0
    assert b.step(0.25, 'brake', ['mission'])
    assert not b.step(0.31, None, ['mission'])                 # 0.25초 뒤 끝 (계속 0 을 보내 수동조작을 막지 않음)
    b2 = Brake()
    b2.step(0.0, 'mission', [])
    assert not b2.step(0.05, 'mission', ['follow'])            # 작업 잠금이 다가가기만 막음: 임무는 그대로
    b3 = Brake()
    b3.step(0.0, 'mission', [])
    assert not b3.step(0.6, None, [])                          # 그냥 끊김(잠금 아님) → 빅핑키 0.5초 타임아웃에 맡김


def test_brake_then_lock_keeps_stopped():
    """'멈춰' 순간의 흐름: 임무 통과 → 멈춤 잠금 → 브레이크 0 → 계속 막힘."""
    m, b = mux(), Brake()
    m.feed('mission', 0.0)
    assert b.step(0.0, *_sel(m, 0.0)) is False
    set_locks(m, 0.05, stop=True)
    m.feed('mission', 0.05)
    assert b.step(0.05, *_sel(m, 0.05))
    m.feed('brake', 0.05)
    assert m.select(0.1)[0] == 'brake'
    set_locks(m, 0.4, stop=True)
    m.feed('mission', 0.4)
    assert m.select(0.4)[0] is None and m.select(0.4)[1] == 'stop_lock(mission)'


def _sel(m, now):
    who, _, blocked = m.select(now)
    return who, blocked


def test_zero_command_block_is_not_announced():
    """12-02 실기: 가져와줘 시작 때 꺼지는 다가가기가 보낸 정지(0)가 '바퀴 막힘'으로 떴음."""
    assert blocked_text('arm_moving(follow)', moving=set()) == ''
    assert blocked_text('arm_moving(follow,mission)', moving={'mission'}) == '바퀴 막힘: mission ← 팔이 움직이는 중'
    assert blocked_text('arm_moving(follow)') == '바퀴 막힘: follow ← 팔이 움직이는 중'   # moving 없이 부르면 예전처럼


def test_dock_blocked_while_arm_busy():
    """12-14 도킹(55): 팔 작업 잠금(60)이면 막힘, 팔이 idle 이면 통과 (팔이 트레이를 받치거나 공구를 든 채 들어가지 않게)."""
    with open(CFG) as f:
        src, locks, params = load_config(yaml.safe_load(f))
    pr = {e.name: e.priority for e in src + locks}
    assert pr['dock'] < pr['arm_lock'] < pr['mission']
    assert pr['dock'] > pr['follow']
