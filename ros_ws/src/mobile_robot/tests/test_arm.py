"""팔 안전 규칙 (tray_teach.py, arm_server.py): 가짜 팔로."""
import json
import threading
import time

import pytest

import tray_teach as tt
import arm_server as a

MOT = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']


def P(pan, lift, g=59.0, **k):
    return dict(q={'shoulder_pan': pan, 'shoulder_lift': lift, 'elbow_flex': 0.0, 'wrist_flex': 0.0,
                   'wrist_roll': 0.0, 'gripper': g}, slow=False, **k)


class FakeArm:
    """보낸 목표를 매 틱 절반씩 따라가는 팔. blocked 관절은 안 움직임 (부딪힘 흉내)."""

    def __init__(self, q, blocked=()):
        self.q, self.blocked, self.sent = dict(q), set(blocked), []

    def get_observation(self):
        return {f'{m}.pos': v for m, v in self.q.items()}

    def send_action(self, x):
        self.sent.append(dict(x))
        for k, v in x.items():
            m = k[:-4]
            if m not in self.blocked:
                self.q[m] += (v - self.q[m]) * 0.5


class GC:
    def full(self): pass
    def hold(self): pass


@pytest.fixture
def seq(tmp_path, monkeypatch):
    f = tmp_path / 'seq.json'
    d = {'cycle': [P(0, -60)] + [P(50, -10)] * 5 + [P(99, -10), P(40, -20), P(10, -30), P(0, -50), P(0, -60)],
         'give': [P(97.7, -11, 47)],
         'give_grid': [P(97.4, -30), P(97.5, -11), P(97.2, 5)],
         'release': [P(97.7, -11, 47, grip='open'), P(99.7, -44), P(0.6, -57)],
         'pick_driver': [P(0.4, -58), P(-5, -8), P(-4, -2), P(-4, 5), P(-4, 5, 57, grip='close'), P(-3, 0, 48),
                         P(-3, -16, 48)]}
    f.write_text(json.dumps(d))
    monkeypatch.setattr(tt, 'FILE', str(f))
    return d


def server(q, state='holding', grip=None, blocked=()):
    A = object.__new__(a.Arm)
    A.r, A.state, A.grip_cmd, A.hold_q = FakeArm(q, blocked), state, grip, None
    A.seq_name, A.support_end, A.speed = 'cycle', 6, 1.0
    A.worker, A.lock, A.stop_evt, A.track_end = None, threading.Lock(), threading.Event(), threading.Event()
    A.gc, A.msg, A.kind, A.wrap_msg = GC(), '', 'run', ''
    A.track_tgt, A.track_t, A.track_env, A.track_info = None, 0.0, None, {}
    A.drop = lambda e: (_ for _ in ()).throw(e)
    A.set = lambda st, msg: setattr(A, 'state', st)
    return A


# ---------- tray_teach ----------
def test_build_grip_marks_and_reverse(seq):
    fwd = [q['gripper'] for q, _ in tt.build(seq['pick_driver'])]
    assert fwd[:4] == [59, 59, 59, 59] and fwd[4:] == [tt.GRIP_FIRM] * 3        # c 부터 꽉
    # 거꾸로 + 쥐기 표시가 있으면 arm_server 는 start_closed=False 로 부름 (앞으로 계산 후 뒤집기)
    rev = [q['gripper'] for q, _ in tt.build(seq['pick_driver'], reverse=True)]
    assert rev[:3] == [tt.GRIP_FIRM] * 3 and rev[3] > tt.GRIP_FIRM               # 거꾸로: 쥐었던 자리에서 열림
    rel = [q['gripper'] for q, _ in tt.build(seq['release'], start_closed=True)]
    assert rel[0] >= tt.GRIP_OPEN                                                # o 점은 실제로 연다


def test_blend_keeps_firm_grip_from_start():
    cur = {m: 0.0 for m in MOT}
    cur['gripper'] = 48.7
    tgt = {m: 50.0 for m in MOT}
    tgt['gripper'] = tt.GRIP_FIRM
    assert tt.blend(cur, tgt, 0.05)['gripper'] == tt.GRIP_FIRM


def test_wrap_risk_blocks_full_turn():
    cur = {m: 0.0 for m in tt.ARM}
    cur['shoulder_pan'] = 99.0
    tgt = dict(cur, shoulder_pan=-99.0)
    assert tt.wrap_risk(cur, tgt)


def test_at_home(seq):
    assert tt.at_home(P(0.3, -59)['q'], seq) and not tt.at_home(P(97, -11)['q'], seq)


# ---------- arm_server: 직접 자세·범위 ----------
def test_direct_path_clamps_slightly_over_and_rejects_far(seq):
    A = server(P(97.5, -16)['q'], grip=tt.GRIP_FIRM)
    p, e = A.direct_path({'qs': [{'q': P(99.1, -11)['q']}]})
    assert not e and p[0][0]['shoulder_pan'] == a.JOINT_HARD and p[0][0]['gripper'] == tt.GRIP_FIRM
    p, e = A.direct_path({'qs': [{'q': P(100.0, -11)['q']}]})
    assert p is None and '거부' in e
    p, e = A.direct_path({'qs': [{'q': P(97.5, -60)['q']}]})                    # 찍은 범위 밖 높이
    assert p is None


# ---------- arm_server: 제자리로 ----------
def test_home_path_choices(seq):
    A = server(P(96, -15)['q'])
    p, e = A.home_path()
    assert not e and p[-1][0]['shoulder_pan'] == 0.6 and all(q['gripper'] >= tt.GRIP_OPEN for q, _ in p)
    assert server(P(0.3, -59)['q']).home_path()[1] == 'already'
    assert '멀어서' in server(P(50, 50)['q']).home_path()[1]
    assert '멀어서' in server(P(96, -15)['q'], grip=tt.GRIP_FIRM).home_path()[1]   # 공구 쥠: 칸 쪽 길만


def test_home_with_tool_puts_it_back_in_slot(seq):
    # 집고 든 자세에서 공구를 쥔 채 '제자리로' → pick 거꾸로: 칸까지 꽉 → 칸에서 열기 → home
    p, e = server(P(-3, -16, 48)['q'], grip=tt.GRIP_FIRM).home_path()
    assert not e and p[0][0]['gripper'] == tt.GRIP_FIRM and p[-1][0]['shoulder_pan'] == 0.4
    opened = [i for i, (q, _) in enumerate(p) if q['gripper'] >= tt.GRIP_OPEN]
    assert opened and all(q['gripper'] == tt.GRIP_FIRM for q, _ in p[:opened[0]])
    assert p[opened[0]][0]['elbow_flex'] == 0.0 and p[opened[0]][0]['shoulder_lift'] == 5


def connect_at(q, monkeypatch):
    A = server(q, state='offline')
    A.resume, A.release_at_home, A.last_err, A.a = 'idle', True, None, None
    off = []
    A.torque = lambda on: off.append(on)
    monkeypatch.setattr(tt, 'follower', lambda _a: A.r)
    monkeypatch.setattr(tt, 'GripCurrent', lambda r: GC())
    A.connect()
    return A, off


def test_start_away_from_home_keeps_torque(seq, monkeypatch):
    A, off = connect_at(P(-3, -16, 50.5)['q'], monkeypatch)      # 공구 쥔 채 꺼졌다 켜짐
    assert off == [] and A.state == 'holding' and A.grip_cmd == tt.GRIP_FIRM
    A, off = connect_at(P(96, -15, 59)['q'], monkeypatch)        # 빈손, home 아님
    assert off == [] and A.state == 'stopped'
    A, off = connect_at(P(0.3, -59)['q'], monkeypatch)           # home
    assert off == [False] and A.state == 'idle'


# ---------- arm_server: 이동 중 충돌 ----------
def test_move_stops_when_blocked(seq, monkeypatch):
    monkeypatch.setattr(a, 'MOVE_ERR_SEC', 0.05)
    A = server(P(0, -60)['q'], blocked={'shoulder_lift'})
    ok = A.move(P(0, 0)['q'], 40.0)
    assert ok is False and '걸려' in A.wrap_msg


def test_move_ok_when_free(seq):
    A = server(P(0, -60)['q'])
    assert A.move(P(0, -50)['q'], 40.0) is True


# ---------- arm_server: 따라가기 ----------
def track(A, seconds, tgt=None):
    t_end = time.time() + seconds
    while time.time() < t_end:
        if tgt is not None:
            A.handle('track', {'q': {m: v for m, v in tgt.items() if m != 'gripper'}})
        time.sleep(0.05)


def test_track_is_smooth_clamped_and_stops_when_targets_stop(seq):
    A = server(P(97.5, -11)['q'], grip=tt.GRIP_FIRM)
    A.hold_q = P(97.5, -11)['q']
    assert A.handle('track_start')[0]
    track(A, 0.6, P(97.5, 60)['q'])                            # 손이 범위 밖으로 확 튐
    lifts = [x['shoulder_lift.pos'] for x in A.r.sent]
    steps = [b - c for c, b in zip(lifts, lifts[1:])]
    assert max(steps) <= a.TRACK_VMAX / tt.HZ + 1e-6                 # 속도 제한
    assert max(lifts) <= 5 + a.DIRECT_MARGIN + 1e-6                   # 찍은 범위 끝에서 잘림
    n = len(A.r.sent)
    time.sleep(a.TRACK_STALE + 1.0)                                    # 목표 끊김 → 감속해서 멈춤
    tail = [x['shoulder_lift.pos'] for x in A.r.sent[n:]]
    assert abs(tail[-1] - tail[-5]) < 1e-3
    assert all(x['gripper.pos'] == tt.GRIP_FIRM for x in A.r.sent)    # 따라가는 내내 꽉
    A.handle('track_stop')
    A.worker.join(3)
    assert A.state == 'holding' and A.hold_q['gripper'] == tt.GRIP_FIRM


def test_track_stops_on_collision(seq, monkeypatch):
    A = server(P(97.5, -11)['q'], grip=tt.GRIP_FIRM, blocked={'shoulder_lift'})
    A.hold_q = P(97.5, -11)['q']
    monkeypatch.setattr(a, 'TRACK_ERR', 1.0)
    A.handle('track_start')
    track(A, 1.5, P(97.5, 5)['q'])
    A.worker.join(3)
    assert A.state == 'holding' and A.track_tgt is None


def test_setup_envelope_allows_height_search_only_with_flag(seq):
    A = server(P(97.7, -11)['q'])
    far = dict(P(97.7, -11)['q'], elbow_flex=-20.0)            # give 에서 팔꿈치 20 단위
    assert A.direct_path({'qs': [{'q': far}]})[0] is None
    p, e = A.direct_path({'qs': [{'q': far}], 'setup': True})
    assert not e and p[0][0]['elbow_flex'] == -20.0
    side = dict(P(92.0, -11)['q'])                              # pan 은 setup 이어도 ±3 까지만
    assert A.direct_path({'qs': [{'q': side}], 'setup': True})[0] is None


def test_track_moving_lag_is_not_collision(seq, monkeypatch):
    """움직이는 동안 팔이 목표보다 늦는 것(지연)은 닿음이 아님 — 실기에서 매번 멈추던 문제."""
    class LaggyArm(FakeArm):
        def send_action(self, x):                       # 목표의 10%씩만 따라오는 느린 팔 → 움직일 때 차이 커짐
            self.sent.append(dict(x))
            for k, v in x.items():
                self.q[k[:-4]] += (v - self.q[k[:-4]]) * 0.012
    A = server(P(97.5, -11)['q'], grip=59.0)
    A.r = LaggyArm(P(97.5, -11)['q'])
    A.hold_q = P(97.5, -11)['q']
    A.handle('track_start', {'setup': True})
    track(A, 2.0, dict(P(97.5, -11)['q'], elbow_flex=-40.0))
    assert A.state == 'tracking'                        # 멈추지 않고 계속 따라감
    A.handle('track_stop')
    A.worker.join(3)


def test_jog_moves_smoothly_and_stops_by_itself(seq):
    """jog: holding 에서 바로 시작, 보내는 동안 움직이고, 안 보내면(키 뗌·프로그램 죽음) 스스로 섬."""
    A = server(P(97.7, -11)['q'], grip=59.0)
    A.hold_q = P(97.7, -11)['q']
    for _ in range(20):                                  # 1초 동안 w 꾹
        ok, msg = A.handle('jog', {'dir': -1, 'joint': 'elbow_flex'})
        assert ok, msg
        time.sleep(0.05)
    assert A.state == 'tracking'
    e1 = A.track_sp['elbow_flex']
    assert -6.0 < e1 < -1.0                               # 위(값 감소)로 몇 단위
    w1 = A.track_sp['wrist_flex']
    assert abs((e1 - 0.0) + (w1 - 0.0)) < 0.5             # 손목 반대 보정 (합 유지)
    time.sleep(a.TRACK_STALE + 1.0)                       # 안 보냄
    e2 = A.track_sp['elbow_flex']
    time.sleep(0.3)
    assert abs(A.track_sp['elbow_flex'] - e2) < 1e-3      # 멈춰 있음
    A.handle('track_stop')
    A.worker.join(3)


def test_jog_rejects_other_joints(seq):
    A = server(P(97.7, -11)['q'])
    A.hold_q = P(97.7, -11)['q']
    ok, msg = A.handle('jog', {'dir': 1, 'joint': 'shoulder_pan'})
    assert not ok
    A.handle('track_stop')
    if A.worker:
        A.worker.join(3)
