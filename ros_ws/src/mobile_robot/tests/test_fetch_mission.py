"""가져와줘 상태 머신 (mobile_robot_mission/fetch_mission.py): 가짜 io 로 흐름만."""
from mobile_robot_mission.fetch_mission import FetchMission


def Q(lift):
    return {'shoulder_pan': 97.7, 'shoulder_lift': lift, 'elbow_flex': -22, 'wrist_flex': 21, 'wrist_roll': 0.5,
            'gripper': 47}


class IO:
    use_pull = True

    def __init__(self, got='pull', grip=50.0, hand=None):
        self.got, self.grip, self.hand_fn = got, grip, hand
        self.t, self.runs, self.said, self.sent, self.st = 0.0, [], [], [], 'holding'
        self.after = 'idle'

    # 공통
    def set_state(self, x): pass
    def say(self, x): self.said.append(x)
    def log(self, x): pass
    def arm_state(self): return 'idle'
    def has_path(self, n): return True
    def cancelled(self): return False

    def arm_run(self, seq, after, reverse=False, **k):
        self.after = after
        self.runs.append((seq + ('-rev' if reverse else ''), k.get('start'), 'open_here' if k.get('open_here') else k.get('grip')))
        return True, ''

    def arm_wait(self):
        self.st = 'holding'
        return self.after

    def arm_sense(self): return {'grip_pos': self.grip}
    def wait_take(self, t, remind=None):
        self.waits = getattr(self, 'waits', 0) + 1
        got = self.got.pop(0) if isinstance(self.got, list) else self.got
        if got == 'remind':                          # 기다리는 중 반쯤 지남 → 안내 한 번 → 같은 기다림 계속
            remind[1]()
            got = self.got.pop(0)
        return got
    def turn(self, d): return False

    # 손
    def now(self): return self.t
    def sleep(self, x): self.t += x

    def hand_frame(self):
        if not self.hand_fn:
            return None
        uv = self.hand_fn(self.t)
        if uv is None:
            return None
        return {'people': [{'id': 1, 'box': [100, 50, 400, 470], 'ls': [150, 150, .9], 'rs': [260, 150, .9],
                            'le': [uv[0] - 20, uv[1], .9], 're': [260, 260, .9],      # 왼손 내밂, 오른손 안 보임
                            'lw': [uv[0], uv[1], .9], 'rw': [0, 0, .1]}]}

    def hand_calib(self): return {'u_ref': 320, 'w': 640, 'points': [{'i': 1, 'v': 150}, {'i': 2, 'v': 250},
                                                                     {'i': 3, 'v': 350}]}
    def path_q(self, n): return [Q(-30), Q(-11), Q(5)]
    def arm_pose(self): return {k: v for k, v in Q(-16).items() if k != 'gripper'}


HAND = {'hfov': 70, 'deadband': 4, 'max_turn': 20, 'turn_sign': 1, 'look_sec': 6}


def seqs(io):
    return [r[0] for r in io.runs]


def test_pull_releases():
    io = IO('pull')
    assert FetchMission(io, 'driver').run() == 'DONE'
    assert seqs(io) == ['pick_driver', 'give', 'release']


def test_timeout_puts_back():
    io = IO('timeout')
    FetchMission(io, 'driver').run()
    assert seqs(io)[-2:] == ['give-rev', 'pick_driver-rev']


def test_hot_puts_back_and_says_so():
    io = IO('hot')
    FetchMission(io, 'driver').run()
    assert seqs(io)[-2:] == ['give-rev', 'pick_driver-rev']
    assert any('뜨거워' in s for s in io.said)


def test_slip_opens_and_fails():
    io = IO('slip')
    assert FetchMission(io, 'driver').run() == 'FAILED'
    assert seqs(io)[-1] == 'release'


def test_empty_grip_retries_once_then_fails():
    io = IO(grip=47.0)
    assert FetchMission(io, 'driver').run() == 'FAILED'
    assert seqs(io) == ['pick_driver', 'pick_driver-rev', 'pick_driver', 'pick_driver-rev']


def reaches(io):
    """계산한 자세로 팔을 보낸 횟수 (open_here 는 빼고)."""
    return [r for r in io.runs if r[0] == '' and r[2] != 'open_here']


def person_frame(lw, le, sh_c=.9, sh_v=150, box=(100, 50, 400, 470), torso_u=None):
    u = torso_u if torso_u is not None else (box[0] + box[2]) / 2
    return {'w': 640, 'people': [{'id': 1, 'box': list(box), 'ls': [u - 55, sh_v, sh_c], 'rs': [u + 55, sh_v, sh_c],
                                  'le': [le[0], le[1], .9], 're': [u + 60, 260, .9],
                                  'lw': [lw[0], lw[1], .9], 'rw': [u + 60, 380, .9]}]}


HANDS_DOWN = person_frame(lw=(200, 400), le=(205, 280))          # 사람은 있는데 두 손 다 내림


# ---------- 2026-12-07 단순화: 한 번 보고, 한 번 내밀고, 기다리는 동안 팔은 안 움직임 ----------
def test_hand_seen_extends_once_then_arm_never_moves_until_release():
    io = IO('pull', hand=lambda t: (320, 300))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert len(reaches(io)) == 1                                 # 한 번만 내밂
    assert io.waits == 1                                         # 기다리는 동안 다시 맞춤 없음
    # 놓기: 팔은 그대로 그리퍼만 열고(open_here) → release 2번부터
    assert io.runs[-2] == ('', None, 'open_here') and io.runs[-1] == ('release', 2, None)


def test_hand_moving_while_waiting_does_not_move_arm():
    """12-07 실기: 잡으려고 뻗는 손을 '손이 옮겨 감'으로 보고 팔을 다시 움직임 (6번 중 5번). 이제 안 움직임."""
    io = IO('pull', hand=lambda t: (320, 300) if t < 8 else (320, 200))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert len(reaches(io)) == 1


def test_person_present_but_no_reaching_hand_extends_to_default_height():
    """사람은 앞에 있는데 손을 안 내밂 → 기본 높이(보정 가운데)로 내밀고 '받으세요'. 사람이 와서 잡으면 됨."""
    class IOd(IO):
        def hand_frame(self): return HANDS_DOWN
    io = IOd('pull')
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert len(reaches(io)) == 1 and 'give' not in seqs(io)
    assert io.runs[-1] == ('release', 2, None)


def test_body_cut_at_handover_distance_never_asks_to_step_back():
    """12-07 실기: 건넬 거리(1.04 m)에선 아래 카메라에 어깨가 잘림 → 예전엔 '한 걸음 뒤로' 후 '가까이' (모순). 이제 안 함."""
    class IOc(IO):
        def hand_frame(self):
            return person_frame(lw=(320, 200), le=(330, 300), sh_c=.1, sh_v=5)   # 어깨 잘림, 왼 아래팔은 위로
    io = IOc('pull')
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert not any('뒤로' in x or '가까이' in x for x in io.said)
    assert len(reaches(io)) == 1


def test_front_camera_alone_is_not_enough_to_extend():
    """앞 카메라에만 사람이 보이면 '있음'이지만, 팔 뻗기 직전 라이다로 거리를 못 재면(손 카메라에 사람이 없음 =
    떠났거나 아주 가까움) 뻗지 않고 제자리에 넣는다 (검토 지적: 0.6 m 검사를 건너뛰고 뻗음)."""
    class IOf(IO):
        def front_sees_person(self): return True
        def person_dist(self): return None
    io = IOf('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert reaches(io) == [] and seqs(io)[-1] == 'pick_driver-rev'


def test_person_left_during_look_does_not_get_arm_extended():
    """처음엔 있었는데 손을 기다리는 사이 떠남 → 거리를 못 잼 → 빈 곳으로 뻗지 않음."""
    class IOl(IO):
        def hand_frame(self): return HANDS_DOWN if self.t < 0.2 else None
        def person_dist(self): return 1.0 if self.t < 0.2 else None
    io = IOl('pull')
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert reaches(io) == [] and seqs(io)[-1] == 'pick_driver-rev'


def test_stop_before_extend_never_sends_arm_out():
    """'멈춰'가 팔 뻗기 직전(거리 재는 중)에 오면 뻗는 명령을 보내지 않는다."""
    class IOc(IO):
        stop = False
        def person_dist(self):
            self.stop = True
            return 1.0
        def cancelled(self): return self.stop
    io = IOc('pull', hand=lambda t: (320, 300))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'STOPPED'
    assert reaches(io) == []


def test_turn_after_search_never_goes_the_wrong_way():
    """검토 지적: 둘러보다 +30° 에서 찾은 뒤 손이 오른쪽이면 오른쪽(−)으로 돌아야 함 (예전 한계 계산은 왼쪽으로 더 돎)."""
    class IOs(IO):
        yaw = 0.0
        def turn(self, d):
            self.yaw += d
            self.turns = getattr(self, 'turns', []) + [d]
            return True
        def hand_frame(self):
            if abs(self.yaw - 30) > 1 and self.yaw < 20:
                return None
            return person_frame(lw=(420, 200), le=(430, 300), torso_u=330)   # 몸은 그 방향, 손은 오른쪽
    io = IOs('pull')
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.turns[0] == 30 and io.turns[1] < 0 and abs(io.yaw) < 1e-6


def test_put_back_after_pose_extend_folds_arm_before_wheels_and_needs_no_give_path():
    """계산한 자세로 내민 뒤 30초: pick 거꾸로(내민 길을 되돌아감)로 넣고, 바퀴는 그다음에. give 경로 없어도 됨."""
    class IOp(IO):
        order = []
        def has_path(self, n): return n != 'give'
        def turn(self, d):
            self.order.append('turn')
            return True
        def arm_run(self, seq, after, reverse=False, **k):
            self.order.append(seq + ('-rev' if reverse else ''))
            return super().arm_run(seq, after, reverse, **k)
    io = IOp('timeout', hand=lambda t: (420, 300))               # 손이 오른쪽 → 몸을 돌림
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert 'give-rev' not in io.order
    assert io.order.index('pick_driver-rev') < len(io.order) - 1 and io.order[-1] == 'turn'


def test_slip_with_pose_opens_in_place():
    io = IO('slip', hand=lambda t: (320, 300))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'FAILED'
    assert io.runs[-2] == ('', None, 'open_here') and io.runs[-1] == ('release', 2, None)


def test_nobody_in_front_puts_tool_back_without_extending():
    """12-02 결정 유지: 앞에 사람이 없으면(둘러봐도) 팔을 뻗지 않고 공구를 제자리에 넣는다."""
    io = IO('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert reaches(io) == [] and seqs(io)[-1] == 'pick_driver-rev'
    assert any('제자리에 넣을게요' in x for x in io.said)


def test_search_turns_toward_person_and_finds_them():
    """앞에 사람이 없으면 그 방향 → 좌우로 돌며(돌고 멈춰서 봄) 찾고, 찾으면 건넨다. 끝나면 돈 만큼 되돌림."""
    class IOs(IO):
        yaw = 0.0

        def turn(self, d):
            self.yaw += d
            self.turns = getattr(self, 'turns', []) + [d]
            return True

        def hand_frame(self):
            if abs(self.yaw - 30) > 1:                   # 사람은 왼쪽 30° 에 서 있음
                return None
            return person_frame(lw=(320, 200), le=(330, 300))
    io = IOs('pull')
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.turns[0] == 30 and abs(io.yaw) < 1e-6      # 30° 돌아서 찾고 → 끝나면 제자리로
    assert len(reaches(io)) == 1


def test_hand_of_person_in_other_direction_is_ignored():
    """그 사람(가져와줘 시작 때 정면) 방향이 아닌 사람에겐 건네지 않는다."""
    class IOo(IO):
        def hand_frame(self):                            # 화면 오른쪽 끝(약 30° 옆)에서만 손을 내미는 사람
            return person_frame(lw=(560, 200), le=(570, 300), box=(480, 50, 640, 470), torso_u=600)
    io = IOo('pull')
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert reaches(io) == [] and seqs(io)[-1] == 'pick_driver-rev'


def test_too_close_person_does_not_get_arm_extended():
    class IOn(IO):
        def person_dist(self): return 0.4
        def hand_frame(self):
            return person_frame(lw=(320, 200), le=(330, 300))
    io = IOn('pull')
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert any('뒤로 가 주세요' in x for x in io.said)
    assert seqs(io)[-1] == 'pick_driver-rev' and reaches(io) == []


def test_reminds_once_inside_one_wait_then_releases():
    """검토 지적: 기다림을 둘로 나누면 당김 기준이 다시 잡힘 → 한 번 기다리는 중에 안내만 한 번."""
    io = IO(['remind', 'pull'], hand=lambda t: (320, 300))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.waits == 1 and sum('받으세요' in x for x in io.said) == 1


def test_never_taken_puts_back_after_full_timeout():
    io = IO(['remind', 'timeout'], hand=lambda t: (320, 300))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.waits == 1 and seqs(io)[-1] == 'pick_driver-rev' and 'give-rev' not in seqs(io)


def test_release_refused_goes_to_stopped_not_failed():
    """그 자리 열기가 거절되면 공구를 든 채 FAILED 로 끝나지 않고 STOPPED (됐어 → 제자리에 넣기). 2026-12-01 실기."""
    class IO4(IO):
        def arm_run(self, seq, after, reverse=False, **k):
            if k.get('open_here'):
                return False, '거절'
            return super().arm_run(seq, after, reverse, **k)
    io = IO4('pull', hand=lambda t: (320, 300))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'STOPPED'


def test_finds_hand_at_low_fps():
    """카메라가 초당 3장이어도 손을 찾는다 (12-07 실기: 손 카메라 1.7~7장/s)."""
    io = IO('pull', hand=lambda t: (320, 300) if int(t * 20) % 7 == 0 else None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert len(reaches(io)) == 1


def test_hand_camera_down_stops_before_picking():
    """12-02 실기: 손 카메라 노드가 죽은 채 가져와줘 → 이제 집기 전에 멈춤."""
    class IOd(IO):
        def hand_camera_ok(self): return False
    io = IOd('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'FAILED'
    assert seqs(io) == [] and any('아래 카메라' in x for x in io.said)


def test_hand_camera_drops_after_pick_puts_back():
    class IOd(IO):
        def hand_camera_ok(self): return self.t < 0.5            # 집은 뒤 끊김
    io = IOd('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert seqs(io)[-1] == 'pick_driver-rev' and reaches(io) == []


def test_slot_table_picks_from_the_tools_slot_and_puts_back_there():
    """D28: 적재표로 칸을 찾아 pick_slot<N>. 칸 경로가 없으면 예전 pick_<공구>. 되돌려 넣기도 같은 칸."""
    from mobile_robot_mission.fetch_mission import pick_path, recover
    have = {'pick_slot2', 'pick_driver'}
    assert pick_path('wrench', ['driver', 'wrench'], have.__contains__) == (2, 'pick_slot2')
    assert pick_path('driver', ['driver', 'wrench'], have.__contains__) == (1, 'pick_driver')   # 아직 예전 이름
    assert pick_path('hammer', ['driver', 'wrench'], have.__contains__) == (None, 'pick_hammer')
    io = IO()
    assert FetchMission(io, 'wrench', pick='pick_slot2', slot=2).run() == 'DONE'
    assert seqs(io)[0] == 'pick_slot2'
    io = IO()
    recover(io, 'wrench', False, 0.0, 'pick_slot2')
    assert seqs(io)[-1] == 'pick_slot2-rev'


# ---------- 모방학습으로 잡기 (D40) ----------
class IOP(IO):
    """정책 노드 흉내: 결과를 차례로 돌려줌. 경로 길이 8 (home, p2, 칸 위 3번, …, 7번 들고 있는 자세, 8)."""
    def __init__(self, results, **k):
        super().__init__(**k)
        self.results, self.policy_calls = list(results), []

    def run_policy(self, name, tool, slot):
        self.policy_calls.append((name, slot))
        r = self.results.pop(0) if self.results else {'success': True, 'reason': 'ok', 'message': ''}
        return None if r is None else r

    def arm_run(self, seq, after, reverse=False, **k):
        self.after = after
        self.runs.append((seq + ('-rev' if reverse else ''), k.get('start'), k.get('end')))
        return True, ''

    def path_q(self, n): return [Q(-30)] * 8


OK = {'success': True, 'reason': 'ok', 'message': '쥠'}


def fail(reason):
    return {'success': False, 'reason': reason, 'message': reason}


def test_policy_grasp_goes_to_p3_then_policy_then_resumes_at_lift_point():
    io = IOP([OK])
    assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'DONE'
    assert io.runs[:3] == [('pick_slot2', None, 2), ('', None, None), ('pick_slot2', 6, None)]     # 칸 위까지 → 6번(들어 올린 점)부터
    assert io.policy_calls == [('grasp', 2)]


def test_policy_timeout_retries_once_then_coordinate_path_from_p3():
    io = IOP([fail('timeout'), fail('timeout')])
    assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'DONE'
    assert io.policy_calls == [('grasp', 2), ('grasp', 2)]
    assert io.runs[:4] == [('pick_slot2', None, 2), ('', None, None), ('', None, None), ('pick_slot2', 3, None)]   # 다시 할 땐 칸 위 한 점, 좌표도 3번부터


def test_policy_empty_twice_says_slot_empty_and_goes_home_without_coordinate_grab():
    """D46 (사용자 A): 손목 카메라가 두 번 다 빈 집게 → 칸이 빈 것. 좌표로 또 잡지 않음 (확인 없이 빈손을 가져갈 수 있음)."""
    io = IOP([fail('empty'), fail('empty')])
    assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'FAILED'
    assert io.policy_calls == [('grasp', 2), ('grasp', 2)]
    assert io.runs == [('pick_slot2', None, 2), ('', None, None), ('', None, None), ('pick_slot2-rev', 6, None)]   # 칸 위 → home
    assert io.after == 'idle' and any('없는 것 같아요' in t for t in io.said)


def test_policy_empty_then_ok_on_retry_continues():
    io = IOP([fail('empty'), OK])
    assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'DONE'
    assert io.policy_calls == [('grasp', 2), ('grasp', 2)]


def test_policy_too_deep_does_not_retry_or_fall_back_and_goes_home_from_p3():
    """공구가 밀렸을 수 있음 → 다시 잡지도, 좌표로 내려가지도 않음 (교차 검증 12-09)."""
    io = IOP([fail('too_deep')])
    assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'FAILED'
    assert io.policy_calls == [('grasp', 2)]
    assert io.runs == [('pick_slot2', None, 2), ('', None, None), ('pick_slot2-rev', 6, None)]       # 8개 경로를 거꾸로 = 칸 위(3번)부터
    assert io.after == 'idle'


def test_policy_error_or_unknown_reason_does_not_move_the_arm():
    for r in (fail('error'), fail('')):                       # 검토 12-09: 모르는 이유를 빈손처럼 다시 하면 칸 안에서 휘두름
        io = IOP([r])
        assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'FAILED'
        assert io.runs == [('pick_slot2', None, 2), ('', None, None)] and io.policy_calls == [('grasp', 2)]


def test_no_policy_node_or_no_model_uses_coordinate_path_from_p3():
    for r in (None, fail('no_model')):
        io = IOP([r])
        assert FetchMission(io, 'hammer', pick='pick_slot1', slot=1, policy=True).run() == 'DONE'
        assert io.runs[:3] == [('pick_slot1', None, 2), ('', None, None), ('pick_slot1', 3, None)]


def test_policy_off_is_unchanged():
    io = IOP([])
    assert FetchMission(io, 'hammer', pick='pick_slot1', slot=1).run() == 'DONE'
    assert io.policy_calls == [] and io.runs[0] == ('pick_slot1', None, None)


def test_policy_grasp_puts_back_by_policy_place():
    """안 가져가면: 들고 있는 자세 → 정책으로 쥐었던 자세에 내려놓기 → 칸 위에서 home. 좌표 경로로 내려가지 않음."""
    io = IOP([OK], got='timeout')
    assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'DONE'
    assert io.policy_calls == [('grasp', 2), ('place', 2)]
    assert io.runs[-2:] == [('pick_slot2-rev', None, 3), ('pick_slot2-rev', 6, None)]   # 8·7·6번 → place → 칸 위에서 home


def test_stop_during_policy_then_confirm_retreats_and_goes_home():
    from mobile_robot_mission.fetch_mission import recover
    io = IOP([fail('stopped')])
    m = FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True)
    assert m.run() == 'STOPPED' and m.policy_mid and not m.by_policy
    io2 = IOP([OK])
    assert recover(io2, 'hammer', m.gave, 0.0, 'pick_slot2', slot=2, by_policy=m.by_policy, policy_mid=m.policy_mid) == 'DONE'
    assert io2.policy_calls == [('retreat', 2)] and io2.runs == [('pick_slot2-rev', 6, None)]


def test_stop_while_holding_puts_back_by_place_without_going_to_holding_pose():
    from mobile_robot_mission.fetch_mission import recover
    io = IOP([{'success': False, 'reason': 'stopped_holding', 'message': ''}])
    m = FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True)
    assert m.run() == 'STOPPED' and m.by_policy and m.near_slot and not m.policy_mid
    io2 = IOP([OK])
    assert recover(io2, 'hammer', m.gave, 0.0, 'pick_slot2', slot=2, by_policy=True, near_slot=True) == 'DONE'
    assert io2.policy_calls == [('place', 2)] and io2.runs == [('pick_slot2-rev', 6, None)]


def test_success_then_stop_is_treated_as_holding():
    """검토 12-09: 정책은 쥐고 끝났는데 그사이 "멈춰" → 쥔 것으로 (되돌려 넣기는 place, 공중에서 열지 않음)."""
    class IOc(IOP):
        def cancelled(self): return bool(self.policy_calls)
    io = IOc([OK])
    m = FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True)
    assert m.run() == 'STOPPED' and m.by_policy and not m.policy_mid


def test_hand_camera_paused_on_purpose_is_alive_but_not_ready():
    """D41: 정책이 위·손목을 쓰느라 손 카메라가 장치를 놓은 동안 = 노드는 살아 있음(콘솔 경고 없음), 손은 못 봄."""
    import time
    import mobile_robot_mission.mission_node as mn
    n = object.__new__(mn.MissionNode)
    n.wrists, n.wrists_t = {'people': [], 'paused': True}, time.time()
    assert not n.hand_camera_ok() and n.hand_frame() is None
    n.wrists = {'people': [], 'w': 640}
    assert n.hand_camera_ok() and n.hand_frame() == n.wrists


def test_check_says_camera_was_handed_over_not_broken():
    class IOh(IO):
        def hand_camera_ok(self): return False
        def hand_camera_paused(self): return True
    io = IOh()
    assert FetchMission(io, 'driver', hand=HAND).run() == 'FAILED'
    assert '넘겨' in io.said[-1] and io.runs == []


def test_policy_node_lost_stops_and_cleanup_waits_for_policy_retreat():
    """D47: 잡는 중 정책 노드가 죽음 → 멈춤(STOPPED), 정리는 다시 켠 정책 노드의 retreat (좌표로 칸 근처에서 휘두르지 않음)."""
    from mobile_robot_mission.fetch_mission import recover
    io = IOP([fail('lost')])
    m = FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True)
    assert m.run() == 'STOPPED' and m.policy_mid and any('다시 켠' in t for t in io.said)
    assert io.runs == [('pick_slot2', None, 2), ('', None, None)]
    io2 = IOP([OK])
    assert recover(io2, 'hammer', m.gave, 0.0, 'pick_slot2', slot=2, by_policy=m.by_policy, policy_mid=m.policy_mid) == 'DONE'
    assert io2.policy_calls == [('retreat', 2)]


def test_approach_p3_from_above_then_straight_down():
    """D54: 2번 점까지 경로 → 3번보다 위(3→4 반대 방향 0.3) → 수직으로 3번. 그리퍼는 찍어 둔 값 그대로."""
    class IOQ(IOP):
        def arm_run(self, seq, after, reverse=False, **k):
            if k.get('qs'):
                self.qs = k['qs']
            return super().arm_run(seq, after, reverse, **k)

        def path_q(self, n):
            return [Q(-30), Q(-20), Q(-10), Q(10), Q(15), Q(0), Q(-30), Q(-30)]
    io = IOQ([OK])
    FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run()
    up, p3 = io.qs[0]['q'], io.qs[1]['q']                       # 3번보다 0.3 위 → 정책 시작 = 3번보다 0.1 위 (D55)
    assert abs(p3['shoulder_lift'] - (-10 - 0.1 * 20)) < 1e-9 and up['shoulder_lift'] == -10 - 0.3 * 20
    assert io.qs[1]['slow'] and io.qs[0]['keep_grip']
    assert up['shoulder_pan'] == p3['shoulder_pan'] and up['wrist_roll'] == p3['wrist_roll']


# ---------- 넣어줘 (D55) ----------
class IOS(IOP):
    def arm_run(self, seq, after, reverse=False, **k):
        self.after = after
        self.runs.append((seq + ('-rev' if reverse else ''), k.get('end'), 'open_here' if k.get('open_here') else k.get('grip')))
        return True, ''

    def path_q(self, n):
        return [Q(-30 + i) for i in range(8)]


def test_store_receives_with_wrist_camera_then_places_by_coordinates():
    from mobile_robot_mission.fetch_mission import StoreMission
    io = IOS([OK, OK])                                     # receive ok → check ok
    assert StoreMission(io, '', 1, 'pick_slot1').run() == 'DONE'
    assert io.policy_calls == [('receive', 1), ('check', 1)]
    assert io.runs[0] == ('', None, 'open') and io.runs[1] == ('', None, 'open')            # home→7번 바로, 고정 give 도 열린 채 (D56)
    assert not any(r[0] in ('give', 'pick_slot1') for r in io.runs[:3])                    # 칸 쪽에 안 감, give 경로 이름으로 안 돌림
    assert ('', None, 'open_here') in io.runs and ('', None, 'firm') in io.runs
    assert io.runs[-1][0] == 'pick_slot1-rev'                                                # 좌표로 칸에 넣기
    assert '잡을게요.' in io.said


def test_store_empty_after_close_opens_and_asks_once_more_then_gives_up():
    from mobile_robot_mission.fetch_mission import StoreMission
    io = IOS([OK, fail('empty'), OK, fail('empty')])
    assert StoreMission(io, 'driver', 1, 'pick_slot1').run() == 'FAILED'
    assert [c[0] for c in io.policy_calls] == ['receive', 'check', 'receive', 'check']
    assert not any(r[0] == 'pick_slot1-rev' for r in io.runs)                              # 빈손으로 칸에 가지 않음
    assert any('다시 넣어' in t for t in io.said)


def test_store_timeout_or_no_camera_goes_back_without_closing():
    from mobile_robot_mission.fetch_mission import StoreMission
    for r in (fail('timeout'), None):
        io = IOS([r])
        assert StoreMission(io, '', 2, 'pick_slot2').run() == 'FAILED'
        assert ('', None, 'firm') not in io.runs and io.policy_calls == [('receive', 2)]


def test_store_give_uses_taught_slow_flags_like_fetch():
    """12-10: 넣어줘의 내밀기(qs)는 찍어 둔 '천천히' 표시 그대로 (마지막을 천천히로 고정해 15초 → 가져와줘 3초와 같게).
    표시를 못 읽으면 예전처럼 마지막만 천천히."""
    from mobile_robot_mission.fetch_mission import StoreMission

    class IOG(IOS):
        def __init__(self, res, flags):
            super().__init__(res)
            self.flags, self.qs_all = flags, []

        def arm_run(self, seq, after, reverse=False, **k):
            if k.get('qs'):
                self.qs_all.append(k['qs'])
            return super().arm_run(seq, after, reverse, **k)

        def path_slow(self, n):
            return self.flags
    io = IOG([OK, OK], [False] * 8)
    assert StoreMission(io, '', 1, 'pick_slot1').run() == 'DONE'
    give = io.qs_all[1]                                     # [0] = home→7번, [1] = 내밀기
    assert len(give) == 8 and not any(w['slow'] for w in give)
    io = IOG([OK, OK], [])                                  # 못 읽음 → 예전 그대로
    StoreMission(io, '', 1, 'pick_slot1').run()
    assert [w['slow'] for w in io.qs_all[1]] == [False] * 7 + [True]


# ---------- 임무 기록 (12-10) ----------
class IOR(IOS):
    """임무 기록 받기: mission_record·slot_put 을 메모리에."""
    def __init__(self, res, **k):
        super().__init__(res, **k)
        self.records, self.slots_put = [], {2: {'how': 'coord'}}

    def mission_record(self, rec):
        self.records.append(rec)

    def slot_put(self, slot):
        return self.slots_put.get(slot)

    def set_slot_put(self, slot, how):
        self.slots_put[slot] = {'how': how}


def test_record_fetch_policy_timeout_then_coordinate_and_given_out():
    io = IOR([fail('timeout'), fail('timeout')])
    io.runs = []
    assert FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run() == 'DONE'
    r = io.records[-1]
    assert r['kind'] == 'fetch' and r['slot_before'] == {'how': 'coord'}            # 넣어줘로 좌표로 넣은 칸이었음
    assert r['pick'] == 'coord_after_policy' and r['policy'] == ['timeout', 'timeout']
    assert r['put'] == 'given_out' and io.slots_put[2]['how'] == 'given_out' and r['result'] == 'DONE'
    assert any('좌표로' in e[2] for e in r['events'])


def test_record_fetch_by_policy_put_back_and_store_by_coords():
    from mobile_robot_mission.fetch_mission import StoreMission
    io = IOR([OK, OK], got='timeout')                     # 정책으로 쥠 → 안 가져감 → place 로 되돌려 넣음
    FetchMission(io, 'hammer', pick='pick_slot2', slot=2, policy=True).run()
    assert io.records[-1]['pick'] == 'policy' and io.records[-1]['put'] == 'policy_place'
    io = IOR([OK, OK])
    assert StoreMission(io, 'driver', 1, 'pick_slot1').run() == 'DONE'
    assert io.records[-1]['kind'] == 'store' and io.records[-1]['put'] == 'coord' and io.slots_put[1]['how'] == 'coord'


def test_record_failure_in_io_does_not_break_mission():
    class Broken(IOS):
        def mission_record(self, rec):
            raise OSError('disk')

        def set_slot_put(self, slot, how):
            raise OSError('disk')
    from mobile_robot_mission.fetch_mission import StoreMission
    assert StoreMission(Broken([OK, OK]), 'driver', 1, 'pick_slot1').run() == 'DONE'


def test_mission_record_files(tmp_path):
    from mobile_robot_mission import mission_record as M
    M.set_slot_put(1, 'coord', root=str(tmp_path))
    M.set_slot_put(2, 'given_out', root=str(tmp_path))
    assert M.slot_put(1, root=str(tmp_path))['how'] == 'coord' and M.slot_put(3, root=str(tmp_path)) is None
    M.write({'kind': 'fetch', 'slot': 1}, root=str(tmp_path))
    import glob
    import json
    f = glob.glob(str(tmp_path / '*' / 'mission.jsonl'))
    assert len(f) == 1 and json.loads(open(f[0]).read())['slot'] == 1
