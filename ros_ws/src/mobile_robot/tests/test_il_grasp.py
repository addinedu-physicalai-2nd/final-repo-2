"""모방학습 잡기 루프 (scripts/il_grasp.py, D40): 가짜 팔·카메라·정책으로 끝나는 길과 안전 멈춤만."""
import il_grasp as G
from mobile_robot_arm import il_core as c
from mobile_robot_arm.joint_units import lerobot_to_rad

P3 = {'joint1': 0.0, 'joint2': -0.5, 'joint3': 0.5, 'joint4': 0.5, 'joint5': 0.0}
P4 = {'joint1': 0.0, 'joint2': -0.3, 'joint3': 0.3, 'joint4': 0.6, 'joint5': 0.0}


class Arm:
    def __init__(self, grip_u=50.0):
        self.q = dict(P3, gripper_joint_1=c.GRIP_OPEN)
        self.grip_u, self.streams, self.gos, self.holds, self.vels = grip_u, 0, [], [], []

    def follower(self):
        return dict(self.q)

    def stream(self, q, grip, dt):
        self.streams += 1
        self.q.update(q)
        self.q['gripper_joint_1'] = lerobot_to_rad('gripper', self.grip_u) if grip == c.GRIP_FIRM else grip

    def hold_here(self, grip=None):
        self.holds.append(grip)

    def go(self, q, grip, vel=None, tol=None, stop=None):
        if stop is not None and stop():
            self.hold_here()
            raise G.Stopped()
        self.vels.append(vel)
        self.gos.append((dict(q), grip))
        self.q.update({m: q[m] for m in c.ARM})


class Cams:
    def read(self):
        return {'top': 0, 'wrist': 0}


class Clock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.001)                             # 루프가 정한 만큼 (배속을 가리지 않게)


def policy(target, close_after=0):
    n = {'k': 0}

    def infer(obs):
        n['k'] += 1
        g = c.GRIP_FIRM if n['k'] > close_after else c.GRIP_OPEN
        return [target[m] for m in c.ARM] + [g]
    return infer


def run(arm, infer, stop=lambda: '', run_max=20.0):
    clk = Clock()
    return G.grasp(arm, Cams(), infer, P3, P4, 1.4, stop, run_max=run_max, now=clk.now, sleep=clk.sleep)


def test_grasp_ok_lifts_with_firm_grip():
    arm = Arm(grip_u=50.0)                                  # 공구에 막혀 50
    down = dict(P3, joint2=-0.35, joint3=0.35)
    reason, q, _ = run(arm, policy(down, close_after=5))
    assert reason == 'ok' and q is not None
    assert arm.gos[-1][1] == c.GRIP_FIRM                    # 쥔 채 들어 올림
    assert c.depth(arm.gos[-1][0], P3, P4) < 1e-6


def test_thin_grip_is_not_called_empty_by_default():
    """12-09 실기: 고리를 잡으면 47.4 (빈손 47.5 와 같음) → 위치로 빈손 판단 안 함, 쥔 채 들어 올림."""
    arm = Arm(grip_u=47.4)
    reason, q, _ = run(arm, policy(P3, close_after=2))
    assert reason == 'ok' and q is not None and arm.gos[-1][1] == c.GRIP_FIRM


def test_empty_check_when_turned_on_opens_and_returns_to_p3():
    arm = Arm(grip_u=47.5)
    clk = Clock()
    reason, q, _ = G.grasp(arm, Cams(), policy(P3, close_after=2), P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep,
                           check_empty=True)
    assert reason == 'empty' and q is None
    assert arm.gos[-1] == (P3, c.GRIP_OPEN)


def test_too_deep_stops_before_sending_and_retreats():
    arm = Arm()
    deep = dict(P3, joint2=0.5, joint3=-0.5)                # 3→4 의 몇 배나 아래
    reason, _, _ = run(arm, policy(deep, close_after=99))
    assert reason == 'too_deep' and arm.streams == 0        # 한 번도 보내지 않고 멈춤
    assert arm.gos[-1] == (P3, c.GRIP_OPEN)


def test_a_bit_too_deep_is_clipped_not_stopped():
    """D45: 기준(1.4)~기준+0.3 은 멈추지 않고 기준 깊이까지만 보냄. 좌우·회전은 그대로."""
    arm, st = Arm(), {}
    v = {m: P4[m] - P3[m] for m in P3}
    want = {m: P3[m] + 1.6 * v[m] for m in P3}
    want['joint1'] = 0.1
    clk = Clock()
    seen = []
    orig = arm.stream
    arm.stream = lambda q, g, dt: (seen.append(c.depth(q, P3, P4)), orig(q, g, dt))
    reason, _, _ = G.grasp(arm, Cams(), policy(want, close_after=8), P3, P4, 1.4, lambda: '',
                           now=clk.now, sleep=clk.sleep, stats=st)
    assert reason == 'ok' and st['clamped'] > 0 and max(seen) <= 1.4 + 1e-6 and abs(arm.q['joint1'] - 0.1) < 0.05


def test_wrist_camera_empty_check_before_lift():
    """D46: 쥔 뒤 들기 전에 손목 카메라로 빈손 확인. 빈손이면 열고 칸 위, 쥠이면 그대로 들어 올림, 카메라 오류면 판단 없이 들기."""
    for empty, want in ((True, 'empty'), (False, 'ok')):
        arm, clk, st = Arm(grip_u=47.4), Clock(), {}
        reason, _, msg = G.grasp(arm, Cams(), policy(P3, close_after=2), P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep,
                                 stats=st, empty_check=lambda: (empty, 0.99 if empty else 0.3))
        assert reason == want and st['empty_score'] == (0.99 if empty else 0.3)
        assert arm.gos[-1] == ((P3, c.GRIP_OPEN) if empty else arm.gos[-1]) and (empty or arm.gos[-1][1] == c.GRIP_FIRM)

    def broken():
        raise RuntimeError('카메라 끊김')
    arm, clk, st = Arm(grip_u=47.4), Clock(), {}
    assert G.grasp(arm, Cams(), policy(P3, close_after=2), P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep,
                   stats=st, empty_check=broken)[0] == 'ok' and 'empty_err' in st


def test_empty_score_same_picture_is_one_and_different_is_low():
    import numpy as np
    rng = np.random.default_rng(0)
    ref = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)
    other = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)
    assert G.empty_score(ref, ref) > 0.99 and G.empty_score((ref * 0.7).astype(np.uint8), ref) > 0.95   # 어두워져도 닮음
    assert G.empty_score(other, ref) < G.EMPTY_SIM


def test_too_far_and_timeout():
    arm = Arm()
    far = dict(P3, joint1=1.5)
    assert run(arm, policy(far, close_after=99))[0] == 'too_far'
    arm = Arm()
    assert run(arm, policy(P3, close_after=10 ** 6), run_max=1.0)[0] == 'timeout'


def test_stop_holds_in_place_without_moving():
    arm = Arm()
    reason, _, _ = run(arm, policy(P3, close_after=99), stop=lambda: '멈춰')
    assert reason == 'stopped' and arm.gos == [] and arm.holds == [None]


def test_stop_while_lifting_holds_and_reports_holding_not_ok():
    """검토 12-09: 들어 올리는 중 "멈춰" → 그 자리 유지, 쥔 채라고 알림 (빈손처럼 열면 공구가 떨어짐)."""
    arm = Arm(grip_u=50.0)
    state = {'lift': False}

    def stop():
        return '멈춰' if state['lift'] else ''

    def fb(phase, sec, step):
        if phase == 'lift':
            state['lift'] = True
    clk = Clock()
    reason, q, _ = G.grasp(arm, Cams(), policy(dict(P3, joint2=-0.35, joint3=0.35), close_after=5), P3, P4, 1.4, stop,
                           feedback=fb, now=clk.now, sleep=clk.sleep)
    assert reason == 'stopped_holding' and q is not None and arm.gos == [] and arm.holds


def test_place_goes_down_to_grasp_pose_then_opens_slowly():
    arm = Arm()
    q = dict(P3, joint2=-0.35, joint3=0.35)
    G.place(arm, q, P3, P4)
    grips = [g for _, g in arm.gos]
    assert grips == [c.GRIP_FIRM, c.GRIP_FIRM, c.GRIP_OPEN, c.GRIP_OPEN, c.GRIP_OPEN]
    assert arm.gos[1][0] == q and arm.gos[-1][0] == P3


def test_straight_pose_keeps_grasp_spot_and_straightens_only_wrist_roll():
    """D51: 쥐었던 자리·높이 그대로, 손목 회전(joint5)만 찍어 둔 쥐는 점처럼."""
    p_grip = dict(P4, joint5=0.02)
    q_grasp = dict(P3, joint2=-0.4, joint3=0.4, joint1=0.05, joint5=-0.52)   # 30° 돌려 쥠
    t = G.straight_pose(q_grasp, p_grip)
    assert t['joint5'] == 0.02 and all(t[m] == q_grasp[m] for m in c.ARM if m != 'joint5')


def test_marks_are_recorded_without_changing_motion_even_if_they_fail():
    arm = Arm(grip_u=50.0)
    seen = []

    def mark(phase):
        seen.append(phase)
        raise ValueError('기록 실패')                       # 기록이 깨져도 잡기는 그대로
    clk = Clock()
    reason, _, _ = G.grasp(arm, Cams(), policy(dict(P3, joint2=-0.35, joint3=0.35), close_after=5), P3, P4, 1.4,
                           lambda: '', now=clk.now, sleep=clk.sleep, mark=mark)
    assert reason == 'ok' and seen == ['start', 'grip', 'held', 'lifted']


def test_wait_stable_waits_for_exposure_to_settle_and_gives_up_otherwise():
    import numpy as np
    clk = Clock()

    def settling():                                         # 켠 직후 1.5초 동안 밝아지다가 멈춤
        b = min(120.0, 40.0 + 60.0 * clk.t)
        return {'top': np.full((48, 64), b), 'wrist': np.full((48, 64), 90.0)}
    assert G.wait_stable(settling, now=clk.now, sleep=clk.sleep)
    assert clk.t >= 1.5                                     # 밝기가 멈춘 뒤에야 True

    clk2 = Clock()

    def flicker():
        return {'top': np.full((48, 64), 100.0 + 30 * (int(clk2.t * 10) % 2)), 'wrist': np.full((48, 64), 90.0)}
    assert not G.wait_stable(flicker, now=clk2.now, sleep=clk2.sleep)

    clk3 = Clock()

    def broken():
        raise RuntimeError('카메라 끊김')
    assert not G.wait_stable(broken, now=clk3.now, sleep=clk3.sleep)


def test_one_slow_inference_is_dropped_and_policy_reset_then_continues():
    """12-09: 노트북이 잠깐 멈춰 추론이 늦으면 그 결과는 버리고(그 자리 유지) 정책을 비운 뒤 이어 감."""
    arm, clk = Arm(grip_u=50.0), Clock()
    down = dict(P3, joint2=-0.35, joint3=0.35)
    base, calls, resets, stalls = policy(down, close_after=8), {'n': 0}, [], []

    def infer(obs):
        calls['n'] += 1
        clk.t += 0.7 if calls['n'] == 3 else 0.005            # 세 번째만 0.7초 (GRACE 1초 안)
        return base(obs)
    st = {}
    reason, _, _ = G.grasp(arm, Cams(), infer, P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep, stats=st,
                           reset=lambda: resets.append(1), on_stall=lambda k, sec, *a: stalls.append(k))
    assert reason == 'ok' and stalls == ['infer'] and resets == [1] and st['stalls'] == 1


def test_too_long_or_too_many_stalls_stop_and_retreat():
    arm, clk = Arm(), Clock()
    base, calls = policy(P3, close_after=99), {'n': 0}

    def very_slow(obs):
        calls['n'] += 1
        clk.t += 1.5 if calls['n'] == 3 else 0.005             # GRACE(1초)를 넘음
        return base(obs)
    reason, _, msg = G.grasp(arm, Cams(), very_slow, P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep)
    assert reason == 'slow' and '멈춤' in msg and arm.gos[-1] == (P3, c.GRIP_OPEN)

    arm, clk = Arm(), Clock()
    calls['n'] = 0

    def often_slow(obs):
        calls['n'] += 1
        clk.t += 0.6 if calls['n'] > 2 else 0.005              # 매번 0.6초 → 3번 넘게 멈춤
        return base(obs)
    assert G.grasp(arm, Cams(), often_slow, P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep)[0] == 'slow'


def test_short_camera_gap_waits_then_continues_long_gap_fails():
    import pytest
    clk = Clock()

    class GapCams:
        def __init__(self, start, length):
            self.start, self.length = start, length

        def read(self):
            if self.start <= clk.t < self.start + self.length:
                raise RuntimeError('카메라 끊김')
            return {'top': 0, 'wrist': 0}
    arm, stalls = Arm(grip_u=50.0), []
    down = dict(P3, joint2=-0.35, joint3=0.35)
    reason, _, _ = G.grasp(arm, GapCams(0.5, 0.6), policy(down, close_after=12), P3, P4, 1.4, lambda: '',
                           now=clk.now, sleep=clk.sleep, on_stall=lambda k, sec, *a: stalls.append(k))
    assert reason == 'ok' and stalls == ['camera']
    arm, stalls, resets = Arm(grip_u=50.0), [], []                # 0.2초 안에 돌아오면 정책은 그대로 (기록만)
    clk.t = 0.0
    reason, _, _ = G.grasp(arm, GapCams(0.5, 0.1), policy(down, close_after=12), P3, P4, 1.4, lambda: '',
                           now=clk.now, sleep=clk.sleep, reset=lambda: resets.append(1),
                           on_stall=lambda k, sec, *a: stalls.append(k))
    assert reason == 'ok' and stalls == ['camera_minor'] and resets == []
    clk.t = 0.0
    with pytest.raises(RuntimeError):                       # 1초 넘게 끊김 → 지금처럼 오류 (정책 노드가 그 자리 유지)
        G.grasp(Arm(), GapCams(0.5, 3.0), policy(P3, close_after=99), P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep)


def test_lend_allowed_to_clean_up_after_takeback():
    from mobile_robot_arm import arm_core as core
    assert core.lend_refusal('stopped', False, 'policy') == ''        # 정책 중 거둬 감 → 정책 노드가 정리
    assert core.lend_refusal('stopped', False, 'run')                  # 좌표 경로에서 멈춘 것은 아님


def test_lift_is_faster_and_speed_factor_shortens_the_policy_part():
    """12-09 사용자 결정: 쥔 채 들기 0.6 rad/s, 재생 배속 옵션 (1.2배면 같은 행동 수를 더 짧게)."""
    down = dict(P3, joint2=-0.35, joint3=0.35)
    times = {}
    for sp in (1.0, 1.2):
        arm, clk = Arm(grip_u=50.0), Clock()
        st = {}
        reason, _, _ = G.grasp(arm, Cams(), policy(down, close_after=30), P3, P4, 1.4, lambda: '',
                               now=clk.now, sleep=clk.sleep, stats=st, speed=sp)
        assert reason == 'ok' and arm.vels[-1] == G.LIFT_VEL
        times[sp] = clk.t
    assert times[1.2] < times[1.0] * 0.95                  # 쥐기 전 구간이 짧아짐 (쥔 뒤 1초는 그대로)


def test_policy_trace_records_without_changing_motion():
    """12-10: trace 를 넘겨도 팔 명령은 같고, 정책 결과마다 한 줄 (시각 + 실제 5 + 목표 5 + 멈춤 수 + 시간 3)."""
    down = dict(P3, joint2=-0.35, joint3=0.35)
    a1, a2, tr = Arm(), Arm(), []
    c1, c2 = Clock(), Clock()
    r1 = G.grasp(a1, Cams(), policy(down, close_after=5), P3, P4, 1.4, lambda: '', now=c1.now, sleep=c1.sleep)
    r2 = G.grasp(a2, Cams(), policy(down, close_after=5), P3, P4, 1.4, lambda: '', now=c2.now, sleep=c2.sleep, trace=tr)
    assert r1[0] == r2[0] == 'ok' and a1.streams == a2.streams and a1.gos == a2.gos
    assert len(tr) >= 5 and all(len(row) == 1 + 2 * len(c.ARM) + 5 for row in tr)
    assert tr[0][1 + len(c.ARM) + 1] == round(down['joint2'], 4)     # 목표 열


def test_report_smooth_finds_chunk_jump_and_skips_stall_reset():
    import il_grasp_report as R
    js = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']

    def rows(stall_at=None):
        out, x = [], 0.0
        for i in range(30):                                  # 15 Hz, 목표가 0.01 rad 씩 고르게 가다 15번째에 0.05 튐
            x += 0.05 if i == 15 else 0.01
            s = 1 if stall_at is not None and i >= stall_at else 0
            out.append([i / 15] + [x] * 5 + [x] * 5 + [s])
        return out
    smooth = R.smooth({'policy_trace': {'joints': js, 'rows': rows()}})
    assert smooth['cmd'][0] > 30 and smooth['cmd'][1] < 1             # 튄 곳만 큼, 가운데는 거의 0
    skipped = R.smooth({'policy_trace': {'joints': js, 'rows': rows(stall_at=15)}})
    assert skipped['cmd'][0] < 1                                      # 멈춤으로 비운 자리의 튐은 뺌
    assert R.smooth({}) is None
    lines = R.by_slot([{'slot': 2, 'blend': 0.0, 'reason': 'ok', 'start': {'t': 0}, 'grip': {'t': 3},
                        'policy_trace': {'joints': js, 'rows': rows()}}])
    assert any('2번 칸 블렌딩 0.0: 1판' in ln for ln in lines)


def test_top_shift_measures_camera_move_in_pixels():
    """12-10: 위 카메라가 정답 사진에서 밀린 양 (위상 상관). 무늬를 12px 오른쪽·5px 아래로 옮기면 그만큼."""
    import numpy as np
    rng = np.random.default_rng(0)
    base = (rng.random((480 + 40, 640 + 40)) * 255).astype(np.uint8)
    import cv2
    base = cv2.GaussianBlur(base, (9, 9), 3)
    ref = np.dstack([base[20:500, 20:660]] * 3)
    moved = np.dstack([base[15:495, 8:648]] * 3)            # 화면이 오른쪽 12·아래 5 로 밀림
    dx, dy, d, resp = G.top_shift(moved, ref)
    assert abs(dx - 12) < 1.5 and abs(dy - 5) < 1.5 and resp > 0.3
    assert G.top_shift(ref, ref)[2] < 0.5


def test_trace_rows_carry_timing_columns():
    tr = []
    clk = Clock()
    G.grasp(Arm(), Cams(), policy(dict(P3, joint2=-0.35, joint3=0.35), close_after=5), P3, P4, 1.4, lambda: '',
            now=clk.now, sleep=clk.sleep, trace=tr)
    k = len(c.ARM)
    assert all(len(r) == 1 + 2 * k + 5 for r in tr)       # 멈춤 수 + 카메라·추론·가장 긴 틱·늦게 깬 sleep


def test_trace_records_late_wakeup_from_sleep():
    """12-10: 쉬라고 한 것보다 늦게 깨면 (다른 스레드가 파이썬을 쥠) 마지막 열에 남음."""
    class LateClock(Clock):
        def sleep(self, s):
            self.t += max(s, 0.001) + 0.2                   # 매번 0.2초 늦게 깸
    tr, clk = [], LateClock()
    G.grasp(Arm(), Cams(), policy(dict(P3, joint2=-0.35, joint3=0.35), close_after=5), P3, P4, 1.4, lambda: '',
            now=clk.now, sleep=clk.sleep, trace=tr)
    assert tr[-1][-1] >= 199                                 # ms


def test_model_location_local_folder_or_hub_name(tmp_path):
    """12-10: 정책 모델은 로컬 폴더 또는 Hub 이름 (leeswallow/act_grasp_slot1)."""
    from il_common import is_hub_id, model_ok
    assert is_hub_id('leeswallow/act_grasp_slot1')
    for p in ('~/il_models/act_grasp/060000', '/home/yeob/x', './a/b', 'noslash', 'a/b/c', '/a', 'a/'):
        assert not is_hub_id(p), p
    assert model_ok(str(tmp_path)) and model_ok('leeswallow/act_grasp_slot2') and not model_ok('~/없는/폴더/여기')


# ---------- C++ 실행 모드 (12-10, C++ 전환 ②): 파이썬은 추론·묶음 보내기만, 끝난 이유로 들기·정리 ----------
class FakeExec:
    """C++ policy_executor 대신: 묶음을 n 개 받으면 reason 으로 끝남. 취소하면 stopped."""
    def __init__(self, reason='held', after=6, q=None):
        self.reason, self.after, self.q = reason, after, q
        self.goal, self.chunks, self.canceled = None, [], False

    def start(self, goal):
        self.goal = goal
        return True, ''

    def publish(self, t0, dt, acts):
        self.chunks.append((t0, dt, acts))

    def latched(self):
        return self.reason == 'held' and len(self.chunks) >= 3

    def _r(self, reason):
        return {'reason': reason, 'latched': self.latched(), 'q_grasp': self.q if self.latched() else [],
                'n_actions': len(self.chunks), 'chunks': len(self.chunks), 'depth_stop': 1.9}

    def result(self):
        return self._r(self.reason) if len(self.chunks) >= self.after else None

    def cancel(self):
        self.canceled = True

    def wait_result(self, sec):
        return self._r('stopped')


def run_exec(arm, ex, stop=lambda: '', future=None, speed=1.0):
    clk = Clock()
    return G.grasp(arm, Cams(), policy(P3, close_after=2), P3, P4, 1.4, stop, now=clk.now, sleep=clk.sleep,
                   executor=ex, future=future, speed=speed, start=dict(P3)), clk


def test_exec_held_lifts_like_python_path_and_sends_same_rules():
    arm = Arm(grip_u=50.0)
    q = [P3[m] + 0.01 for m in c.ARM]
    ex = FakeExec('held', q=q)
    (reason, qg, _), _ = run_exec(arm, ex, future=lambda: [[0.1] * 6, [0.2] * 6])
    assert reason == 'ok' and qg == {m: q[i] for i, m in enumerate(c.ARM)}
    assert arm.streams == 0                                 # 팔에 점을 보내는 건 C++ 만
    assert arm.gos[-1][1] == c.GRIP_FIRM                    # 들기는 파이썬이 그대로
    g = ex.goal
    assert g['deep'] == 1.4 and g['deep_stop'] == G.DEEP_STOP and g['far'] == G.FAR and g['latch_n'] == G.LATCH_N
    assert g['step'] == c.STEP and g['sub'] == c.SUB and g['grip_firm'] == c.GRIP_FIRM and len(g['p3']) == 5
    t0, dt, acts = ex.chunks[0]
    assert abs(dt - 1 / c.FPS) < 1e-12 and len(acts) == 3 and len(acts[0]) == 6   # 지금 동작 + 앞으로 할 동작


def test_exec_chunk_interval_follows_speed():
    ex = FakeExec('held')
    (_, _, _), clk = run_exec(Arm(), ex, speed=1.2)
    assert abs(ex.chunks[0][1] - 1 / (c.FPS * 1.2)) < 1e-12
    assert abs((ex.chunks[1][0] - ex.chunks[0][0]) - 1 / (c.FPS * 1.2)) < 1e-6


def test_exec_safety_stop_retreats_to_p3():
    arm = Arm()
    (reason, q, msg), _ = run_exec(arm, FakeExec('too_deep'))
    assert reason == 'too_deep' and q is None and '1.90' in msg
    assert arm.gos[-1] == (P3, c.GRIP_OPEN)


def test_exec_stop_cancels_cpp_and_holds():
    arm = Arm()
    ex = FakeExec('held', after=10 ** 9)
    n = {'k': 0}

    def stop():
        n['k'] += 1
        return '멈춰' if n['k'] > 4 else ''
    (reason, _, _), _ = run_exec(arm, ex, stop=stop)
    assert ex.canceled and reason.startswith('stopped') and arm.gos == []
    assert arm.holds                                        # 그 자리 유지 (열지 않음)


def test_exec_bad_future_still_sends_current_action():
    def bad():
        raise RuntimeError('no queue')
    ex = FakeExec('held')
    run_exec(Arm(), ex, future=bad)
    assert all(len(a) == 1 for _, _, a in ex.chunks)


def test_exec_start_refused_raises_without_moving():
    class Refuse(FakeExec):
        def start(self, goal):
            return False, 'busy'
    arm = Arm()
    try:
        run_exec(arm, Refuse())
        assert False
    except RuntimeError as e:
        assert 'busy' in str(e)
    assert arm.gos == [] and arm.streams == 0
