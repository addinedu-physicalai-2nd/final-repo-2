"""건넴 거리 D: 공용 계산(geometry), 바퀴 중재(mux), 다가가기 정지, 가져와줘 거리 맞추기."""
import json
import math

import numpy as np

from mobile_robot_common import geometry as geo
from mobile_robot_approach.smooth import SmoothFollower
from mobile_robot_safety.mux_core import blocked_text
from mobile_robot_mission.mission_node import Stall
from mobile_robot_mission.fetch_mission import FetchMission
from test_fetch_mission import IO, HAND


def legs(x, y=0.0, n=8):
    return np.array([[x + 0.02 * i / n, y + 0.1 * (i / n - 0.5)] for i in range(n)])


# ---------- 공용 계산 ----------
def test_person_excluded_from_clearance_but_other_obstacle_not():
    pts = legs(0.9)
    assert geo.front_clearance(pts) < 0.6                      # 예전: 사람 자신이 장애물 → BLOCKED
    p = geo.find_person(pts, (geo.CAM_X, 0.0), 0.0)
    assert geo.front_clearance(pts, exclude=p) == math.inf     # 대상 사람은 뺌
    box = np.vstack([pts, [[0.5, 0.0]]])                       # 사람 앞 다른 물체는 그대로
    assert abs(geo.front_clearance(box, exclude=p) - 0.15) < 1e-6


def test_person_distance_and_bearing():
    d = geo.person_distance(legs(0.8), geo.bearing_from_u(320, 640))
    assert abs(d - 0.8) < 0.03
    assert geo.bearing_from_u(100, 640) > 0 > geo.bearing_from_u(500, 640)     # 왼쪽 +
    assert geo.torso_u({'ls': [200, 0, .9], 'rs': [300, 0, .9]}) == 250
    assert geo.torso_u({'ls': [200, 0, .1], 'box': [100, 0, 300, 400]}) == 200


def test_load_handover_dist(tmp_path):
    f = tmp_path / 'g.json'
    f.write_text(json.dumps({'dist': 0.72}))
    assert geo.load_handover_dist(str(f)) == 0.72
    f.write_text(json.dumps({'dist': 3.0}))                    # 말이 안 되는 값은 안 씀
    assert geo.load_handover_dist(str(f)) is None
    assert geo.load_handover_dist(str(tmp_path / 'none.json')) is None


def test_follower_stops_at_D_not_blocked_by_person():
    c = SmoothFollower(stop_dist=0.7, block_dist=0.25)
    _, _, st = c.step(0.0, 0.05, dist=1.0, heading=0.0, clear=math.inf)
    assert st.startswith('APPROACH')
    for i in range(40):
        _, _, st = c.step(0.05 * (i + 1), 0.05, dist=0.68, heading=0.0, clear=math.inf)
    assert st.startswith('ARRIVED')
    c2 = SmoothFollower(stop_dist=0.7, block_dist=0.25)
    assert c2.step(0, 0.05, dist=1.2, heading=0.0, clear=0.2)[2].startswith('BLOCKED')   # 다른 물체는 막힘


# ---------- 바퀴 중재 ----------
# 바퀴 중재 규칙 자체는 tests/test_wheel_guard.py (twist_mux 설정 파일로 시험)


def test_block_is_announced_not_silent():
    assert blocked_text('arm_moving(mission)') == '바퀴 막힘: mission ← 팔이 움직이는 중'
    assert blocked_text('stop_lock(mission)') == '바퀴 막힘: mission ← 멈춤 잠금'
    assert blocked_text('stop_lock') == ''                    # 아무도 안 움직이려 했으면 알릴 것 없음


def test_stall_detects_wheels_not_moving():
    s = Stall(window=1.5, min_move=1.0)
    assert not s.stuck(0.0, 0.0)
    assert not s.stuck(1.0, 0.3)
    assert s.stuck(1.6, 0.5)                                  # 1.5초 동안 1° 도 안 돎 → 막힘
    s2 = Stall(window=1.5, min_move=1.0)
    for i in range(30):                                       # 계속 도는 중이면 막힘 아님
        assert not s2.stuck(i * 0.1, i * 1.5)
    s3 = Stall()
    s3.stuck(0.0, 0.0)
    s3.pause(1.0)                                             # 일부러 멈춘 시간은 안 셈
    assert not s3.stuck(2.0, 0.0) and not s3.stuck(3.0, 0.0) and s3.stuck(3.6, 0.0)


# ---------- 가져와줘 거리 맞추기 ----------
class DistIO(IO):
    dist_tol, dist_max_move = 0.08, 0.40

    def __init__(self, dists, drive_ok=(True, ''), follow=True, **k):
        super().__init__('pull', hand=lambda t: (320, 300), **k)
        self.dists, self.drive_ok, self.follow = list(dists), drive_ok, follow
        self.drives, self.order = [], []

    def hand_calib(self):
        c = super().hand_calib()
        c['dist'] = 0.70
        return c

    def follow_off(self):
        self.order.append('follow_off')
        return self.follow

    def person_dist(self):
        return self.dists.pop(0) if self.dists else None

    def drive_to(self, D):
        self.order.append('drive')
        self.drives.append(D)
        return self.drive_ok

    def arm_run(self, seq, after, reverse=False, **k):
        self.order.append('arm')
        return super().arm_run(seq, after, reverse, **k)


def test_close_enough_no_drive():
    io = DistIO([0.73])
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.drives == []


def test_a_bit_far_drives_then_rechecks_and_arm_only_after():
    io = DistIO([0.95, 0.71])
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.drives == [0.70]
    # 순서: 다가가기 끄기 → 집기(팔) → 바퀴 → 그다음에야 팔 (바퀴와 팔이 겹치지 않음)
    assert io.order[0] == 'follow_off'
    i = io.order.index('drive')
    assert 'arm' in io.order[:i] and io.order[i + 1] == 'arm'


def test_too_far_no_prompt_no_drive_still_gives():
    """12-07 단순화: 많이 멀면 '가까이 와 주세요' 없이 그대로 내밂 (사람이 와서 잡음). 바퀴는 0.4 m 안일 때만."""
    io = DistIO([1.6, 1.6])
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.drives == [] and not any('가까이' in s for s in io.said)
    assert io.runs[-1] == ('release', 2, None)


def test_too_close_asks_once_then_puts_back_never_reverses():
    io = DistIO([0.4, 0.4, 0.4])
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.drives == [] and sum('뒤로' in s for s in io.said) == 1
    assert io.runs[-1][0] == 'pick_driver-rev'


def test_no_distance_measured_does_not_extend():
    """팔 뻗기 직전 사람 거리를 못 재면 뻗지 않는다 (0.6 m 검사를 건너뛰지 않게)."""
    io = DistIO([])
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.drives == [] and io.runs[-1][0] == 'pick_driver-rev'


def test_follow_not_stopped_refuses_before_moving_anything():
    io = DistIO([0.7], follow=False)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'FAILED'
    assert io.runs == []


def test_steer_turns_toward_person_while_driving():
    from mobile_robot_mission.mission_node import steer
    lin, ang = steer((1.0, 0.0), 0.06)
    assert lin == 0.06 and ang == 0.0                          # 정면: 곧게
    lin, ang = steer((1.0, 0.2), 0.06)                         # 사람이 왼쪽으로 11°: 왼쪽(+)으로 돌며 조금 느리게
    assert ang > 0 and 0 < lin < 0.06
    lin, ang = steer((0.5, -0.6), 0.06)                        # 오른쪽 50°: 제자리에서 오른쪽으로만
    assert lin == 0.0 and ang == -0.3


def test_drive_yaw_added_to_turn_back():
    class YawIO(DistIO):
        last_drive_yaw = 7.0
        turns = []

        def turn(self, d):
            self.turns.append(d)
            return True
    io = YawIO([0.95, 0.71])
    m = FetchMission(io, 'driver', hand=HAND)
    assert m.run() == 'DONE'
    assert io.turns == [-7.0]                                  # 가면서 돈 7° 를 끝나고 되돌림 (손은 정면이라 따로 안 돎)
