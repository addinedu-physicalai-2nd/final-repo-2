"""모방학습 녹화·실행 공용 규칙 (D29·D30)."""
import math

from mobile_robot_arm import il_core as c


def test_units_and_grip_values():
    assert abs(c.U * 100 - math.pi) < 1e-12
    assert c.GRIP_FIRM < c.GRIP_OPEN                         # 꽉 = 더 닫힘
    q = c.to_rad({'shoulder_pan': 0.0, 'gripper': 58.0})
    assert abs(q['joint1'] - 0.0) < 0.01 and abs(q['gripper_joint_1'] - c.to_rad({'gripper': 58.0})['gripper_joint_1']) < 1e-9


def test_depth_and_up_from_go_back_only_as_far_as_went_down():
    p3 = {'joint1': 0.1, 'joint2': 0.2, 'joint3': -0.3, 'joint4': 1.0, 'joint5': 0.0}
    p4 = dict(p3, joint2=0.3, joint3=-0.1, joint4=0.8)
    half = {m: p3[m] + 0.5 * (p4[m] - p3[m]) for m in p3}
    assert abs(c.depth(p3, p3, p4)) < 1e-9 and abs(c.depth(p4, p3, p4) - 1) < 1e-9
    assert abs(c.depth(half, p3, p4) - 0.5) < 1e-9
    up = c.up_from(dict(half, joint1=0.5), p3, p4)
    assert all(abs(up[m] - p3[m]) < 1e-9 for m in c.DOWN) and up['joint1'] == 0.5   # 좌우는 그대로
    above = c.up_from(p3, p3, p4)
    assert above == p3                                       # 안 내려갔으면 더 올리지 않음


def test_follow_step_limits_and_jump_and_match():
    sent = {m: 0.0 for m in c.ARM}
    nxt = c.follow_step(sent, {m: 1.0 for m in c.ARM})
    assert all(abs(nxt[m] - c.STEP) < 1e-12 for m in c.ARM)
    assert c.jumped(sent, dict(sent, joint2=c.JUMP + 0.01)) and not c.jumped(sent, dict(sent, joint2=c.JUMP - 0.01))
    assert c.matched({m: c.MATCH_TOL * 0.9 for m in c.ARM}) and not c.matched(dict({m: 0 for m in c.ARM}, joint3=c.MATCH_TOL))


def test_grip_threshold_both_directions():
    g = c.Grip(1.0, 0.0)
    assert g.ok and g.closed(0.2) and not g.closed(0.5)
    g = c.Grip(0.0, 1.0)                                     # 반전된 리더 그리퍼
    assert g.closed(0.8) and not g.closed(0.5)
    assert not c.Grip(0.5, 0.55).ok


def test_follow_step_limit():
    a = {m: 0.0 for m in c.ARM}
    b = {m: 1.0 for m in c.ARM}
    s = c.follow_step(a, b, c.STEP / c.SUB)
    assert all(abs(s[m] - c.STEP / c.SUB) < 1e-12 for m in c.ARM)


def test_clutch_no_jump():
    p3 = {m: 0.5 for m in c.ARM}
    l0 = {m: 0.5 + 3 * c.U for m in c.ARM}          # 사람이 3단위 어긋나게 맞춤
    assert all(abs(c.clutch(p3, l0, l0)[m] - 0.5) < 1e-12 for m in c.ARM)   # 시작 = 정확히 p3
    lq = {m: l0[m] + 0.1 for m in c.ARM}
    assert all(abs(c.clutch(p3, l0, lq)[m] - 0.6) < 1e-12 for m in c.ARM)


def test_clutch_blend():
    p3 = {m: 0.5 for m in c.ARM}
    l0 = {m: 0.5 + 3 * c.U for m in c.ARM}
    assert all(abs(c.clutch(p3, l0, l0, c.blend_k(0))[m] - 0.5) < 1e-12 for m in c.ARM)      # 시작 = p3
    assert all(abs(c.clutch(p3, l0, l0, c.blend_k(c.BLEND))[m] - l0[m]) < 1e-12 for m in c.ARM)  # 뒤 = 리더 그대로
