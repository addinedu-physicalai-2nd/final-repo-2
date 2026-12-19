"""조립대 도킹 계산 (12-14 D101): Nav2 SimpleNonChargingDock 규칙대로 가르친 자리가 그대로 나오는지."""
import json
import math
import os
import sys

import numpy as np
import pytest
import yaml

ROOT = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, os.path.join(ROOT, 'mobile_robot_docking'))
from mobile_robot_docking import dock_core as dc  # noqa: E402
from mobile_robot_docking import make_config as mc  # noqa: E402

DATA = os.path.join(ROOT, 'mobile_robot_docking', 'data')
START = json.load(open(os.path.join(DATA, 'dock_pose_assembly_start.json')))
FINAL = json.load(open(os.path.join(DATA, 'dock_pose_assembly_final.json')))
CAM = (0.13, 0.0, 0.61)


def same_rot(a, b):
    return abs(abs(float(np.dot(a / np.linalg.norm(a), b / np.linalg.norm(b)))) - 1) < 1e-9


def test_tf2_set_euler_is_y_then_x_then_z():
    a, b, c = 0.3, -0.4, 1.1
    ref = dc.q_mul(dc.q_axis('y', a), dc.q_mul(dc.q_axis('x', b), dc.q_axis('z', c)))
    assert same_rot(dc.tf2_set_euler(a, b, c), ref)


def test_solve_rotation_roundtrip():
    q = dc.q_rpy(0.7, -0.3, 2.5)
    r, p, y = dc.solve_detection_rotation(q)
    assert same_rot(dc.tf2_set_euler(p, r, y), q)               # Nav2: setEuler(pitch, roll, yaw)


def test_camera_tilt_from_both_markers_is_36_deg():
    pitch, err = dc.pitch_from_markers([START, FINAL])
    assert abs(pitch - 36.0) < 0.5 and err < 3.0
    pf, _ = dc.marker_in_base(FINAL, CAM, dc.camera_quat(36.0))
    assert abs(pf[2] - 0.706) < 0.01                             # 테이블 아랫면 ≈ 71 cm
    assert 0.2 < pf[0] < 0.3 and abs(pf[1]) < 0.05               # 로봇 앞 25 cm, 거의 가운데


@pytest.mark.parametrize('rec', [START, FINAL], ids=['start', 'final'])
@pytest.mark.parametrize('pose', [(0, 0, 0), (1.0, 2.0, 30), (-0.4, 0.7, -120)])
def test_taught_spot_comes_back_anywhere(rec, pose):
    """가르칠 때 로봇이 odom 의 어디에 있었든, 도킹 서버 규칙으로 계산한 도킹 자리 = 그 로봇 자리."""
    cq = dc.camera_quat(36.0)
    prm = dc.dock_params(rec, CAM, cq)
    p, q = dc.marker_in_base(rec, CAM, cq)
    qw = dc.q_axis('z', math.radians(pose[2]))
    pw = dc.q_rot(qw, p) + np.array([pose[0], pose[1], 0.0])
    x, y, yaw = dc.nav2_refined(pw, dc.q_mul(qw, q), prm)
    assert abs(x - pose[0]) < 1e-6 and abs(y - pose[1]) < 1e-6
    assert abs(math.atan2(math.sin(yaw - math.radians(pose[2])), math.cos(yaw - math.radians(pose[2])))) < 1e-6


def test_dock_error_zero_at_taught_and_sign():
    cq = dc.camera_quat(36.0)
    taught = dc.marker_in_base(FINAL, CAM, cq)
    assert np.allclose(dc.dock_error(taught, taught), (0, 0, 0), atol=1e-9)
    # 로봇이 가르친 자리보다 3 cm 뒤에 있으면 마커가 3 cm 더 멀리 보임 → 가르친 자리는 앞 +3 cm
    p, q = taught
    behind = (p + np.array([0.03, 0, 0]), q)
    fx, fy, fyaw = dc.dock_error(behind, taught)
    assert abs(fx - 0.03) < 1e-9 and abs(fy) < 1e-9 and abs(fyaw) < 1e-9


def test_forward_gate_counts_new_frames_only():
    """12-14 실기 버그: 50 Hz 로 보는데 사진은 15장/초(간격 0.035~0.070초) → 새 사진이 없을 때 0 으로 되돌리면 절대 못 채움."""
    g = dc.ForwardGate(n_consec=5, max_dist=0.8)
    frames = [0.0, 0.07, 0.105, 0.175, 0.21]                     # 들쭉날쭉한 사진 시각 (계속 보임)
    out, t, i = [], 0.0, 0
    while t < 0.3:
        if i < len(frames) and frames[i] <= t:
            i += 1
        out.append(g.update(t, frames[i - 1] if i else None, 0.1))
        t += 0.02
    assert out[-1] == 'found'
    assert 'found' not in out[:10]                               # 5번째 사진(0.21초) 전엔 안 끝남


def test_forward_gate_resets_after_gap_and_has_limit():
    g = dc.ForwardGate(n_consec=3, max_dist=0.8, gap=0.25)
    assert g.update(0.0, 0.0, 0.1) == 'go' and g.update(0.07, 0.07, 0.1) == 'go'
    assert g.update(0.5, 0.07, 0.1) == 'go' and g.run == 0         # 0.43초 안 보임 → 다시 셈 (테이블 끝 깜빡임)
    assert g.update(0.55, 0.55, 0.1) == 'go' and g.run == 1
    assert dc.ForwardGate().update(1.0, None, 0.81) == 'too_far'


def test_made_config_is_what_is_committed():
    text, pitch = mc.build(START, FINAL, 0.13, 0.61, made='2026-12-14 (D101)')
    with open(os.path.join(ROOT, 'mobile_robot_docking', 'config', 'docking_assembly.yaml')) as f:
        assert f.read() == text                                   # 데이터를 바꾸면 dock_make_config 로 다시
    d = yaml.safe_load(text)['docking_server']['ros__parameters']
    assert d['base_frame'] == 'base_local' and d['fixed_frame'] == 'odom_local'   # D102 노트북 시계 TF
    assert d['controller']['v_linear_max'] <= 0.05                # 첫 시험은 느리게
    assert d['table_dock']['docking_threshold'] <= 0.012
    assert d['docks'] == ['assembly_align', 'assembly_dock']


def test_launch_camera_tf_matches_core():
    x = open(os.path.join(ROOT, 'mobile_robot_docking', 'launch', 'docking.launch.xml')).read()
    q = dc.camera_quat(36.0)
    for name, v in zip(('qx', 'qy', 'qz', 'qw'), q):
        assert f'--{name} {v:.8f}' in x, name
    assert '--frame-id base_local' in x and 'hand_cam_optical_frame' in x and 'odom_tf_relay' in x
    assert '<remap from="cmd_vel" to="/cmd_vel_dock"/>' in x



# ---------- 줄 도킹 (D103) ----------
def sim_lane(start, goal, v, steps=4000, dt=0.02, stop_at=0.0):
    p = start
    for _ in range(steps):
        remain, _, _ = dc.lane_offset(p, goal)
        if (v > 0 and remain <= stop_at) or (v < 0 and remain >= stop_at):
            break
        vv, w = dc.lane_cmd(p, goal, v)
        p = dc.se2(p[0] + vv * math.cos(p[2]) * dt, p[1] + vv * math.sin(p[2]) * dt, p[2] + w * dt)
    return p


def test_lane_offset_signs():
    g = (1.0, 0.0, 0.0)
    remain, lat, dth = dc.lane_offset((0.5, 0.02, math.radians(3)), g)
    assert abs(remain - 0.5) < 1e-9 and abs(lat - 0.02) < 1e-9 and abs(math.degrees(dth) - 3) < 1e-9


@pytest.mark.parametrize('lat0,th0', [(0.03, 0.0), (-0.04, 0.0), (0.0, 4.0), (0.02, -3.0)])
def test_lane_forward_fixes_side_error_with_small_steer(lat0, th0):
    """60 cm 줄에서 옆 3~4 cm·방향 4° 를 고치면서 들어감, 최대 6° 넘게 안 틈 (마커가 화면에 남게)."""
    goal = (0.6, 0.0, 0.0)
    p = (0.0, lat0, math.radians(th0))
    worst = 0.0
    for _ in range(4000):
        remain, lat, dth = dc.lane_offset(p, goal)
        if remain <= 0:
            break
        worst = max(worst, abs(math.degrees(dth)))
        v, w = dc.lane_cmd(p, goal, 0.04)
        p = dc.se2(p[0] + v * math.cos(p[2]) * 0.02, p[1] + v * math.sin(p[2]) * 0.02, p[2] + w * 0.02)
    _, lat, dth = dc.lane_offset(p, goal)
    assert abs(lat) < 0.008 and abs(math.degrees(dth)) < 1.5     # 6° 한도라 60 cm 에서 4 cm → 6 mm 남음 (±1 cm 안, 방향은 끝에서 제자리 마무리)
    assert worst <= max(6.5, abs(th0) + 0.5)


def test_lane_backward_keeps_on_line():
    goal = (0.6, 0.0, 0.0)
    p = sim_lane((0.55, 0.015, 0.0), goal, -0.04, stop_at=0.25)
    remain, lat, _ = dc.lane_offset(p, goal)
    assert remain >= 0.25 and abs(lat) < 0.015                    # 후진하면서 옆이 커지지 않음


def test_se2_compose_inverse():
    a = dc.se2(0.3, -0.2, 0.7)
    b = dc.se2(-1.0, 0.5, -2.0)
    c = dc.se2_compose(dc.se2_inv(a), dc.se2_compose(a, b))
    assert np.allclose(c, b, atol=1e-9)


def test_median_pose_unwraps_angles():
    recs = [{'x': 0.1 * i, 'y': 0, 'z': 1, 'roll': math.radians(a), 'pitch': 0, 'yaw': 0}
            for i, a in enumerate([179, -179, 178, -178, 179.5])]
    m = dc.median_pose(recs)
    assert abs(abs(math.degrees(m['roll'])) - 179.5) < 1e-6 and m['n'] == 5


# ---------- 뒤로 빠지며 가르치기 + 중간점 (D104) ----------
def test_back_gate_lost_after_gap_keeps_last_seen_distance():
    g = dc.BackGate(max_back=1.2, lost_gap=0.5)
    t, s, out = 0.0, 0.0, 'go'
    while out == 'go':
        det = t if s < 0.40 else None                              # 40 cm 빠지면 화면 밖
        out = g.update(t, det if det is not None else g.last_t, s)
        t += 0.02
        s += 0.03 * 0.02
    assert out == 'lost' and abs(g.last_s - 0.40) < 0.002 and g.n > 100


def test_back_gate_no_marker_and_limit():
    assert dc.BackGate().update(1.0, None, 0.05) == 'no_marker'
    g = dc.BackGate(max_back=0.5)
    assert g.update(0.0, 0.0, 0.0) == 'go' and g.update(0.1, 0.1, 0.51) == 'too_far'


def test_plan_teach():
    assert np.allclose(dc.plan_teach(0.40), (0.30, 0.60))
    with pytest.raises(ValueError):
        dc.plan_teach(0.15)                                       # 15 cm 만 빠져도 안 보이면 중간점 둘 곳 없음


def test_rec_stats_median_and_std():
    recs = [{'x': v, 'y': 0.0, 'z': 1.0, 'roll': 3.14, 'pitch': 0.0, 'yaw': 0.0} for v in (0.1, 0.2, 0.3, 5.0)]
    r = dc.rec_stats(recs)
    assert abs(r['x'] - 0.25) < 1e-9 and r['n'] == 4 and r['x_std'] > 1 and r['y_std'] == 0


@pytest.mark.parametrize('pose', [(0, 0, 0), (1.0, -2.0, 40), (-0.3, 0.6, -150)])
def test_mid_and_final_come_back_from_marker(pose):
    """가르칠 때: 최종 F 에서 곧게 s_mid 후진한 곳 M 에서 id10 을 봄. 도킹 때 로봇이 아무 데나(odom) 있어도
    지금 본 id10 으로 계산한 중간점 = M, 최종 = M + s_mid 앞 = F."""
    cq = dc.camera_quat(36.0)
    s_mid = 0.30
    th = math.radians(pose[2])
    F = dc.se2(pose[0], pose[1], th)
    M = dc.se2_compose(F, dc.se2(-s_mid, 0, 0))
    # 마커는 세상에 고정: 가르칠 때 M 에서 본 마커(로봇 기준) = mid 기록
    pm, qm = dc.marker_in_base(FINAL, CAM, cq)                       # 아무 마커 자세 (로봇 기준)
    mid_rec = FINAL
    # 로봇이 M 에서 옆 2 cm·3° 틀어진 R 에 있으면 마커는 R 기준으로 다르게 보임 → 그 기록을 만들어 넣음
    R = dc.se2_compose(M, dc.se2(0.01, 0.02, math.radians(3)))
    rel = dc.se2_compose(dc.se2_inv(R), M)                           # R 기준 M
    c, s = math.cos(rel[2]), math.sin(rel[2])
    p_now = np.array([c * pm[0] - s * pm[1] + rel[0], s * pm[0] + c * pm[1] + rel[1], pm[2]])
    q_now = dc.q_mul(dc.q_axis('z', rel[2]), qm)
    now_rec = rec_from_base(p_now, q_now, cq)
    g = dc.goal_from_marker(R, now_rec, mid_rec, CAM, cq)
    assert np.allclose(g[:2], M[:2], atol=1e-6) and abs(dc.se2(0, 0, g[2] - M[2])[2]) < 1e-6
    f = dc.final_from_mid(g, s_mid)
    assert np.allclose(f[:2], F[:2], atol=1e-6)


def rec_from_base(p, q, cq):
    """로봇 기준 마커 → 카메라 기준 기록 (marker_in_base 의 반대, 시험용)."""
    pc = dc.q_rot(dc.q_inv(cq), np.asarray(p) - np.asarray(CAM))
    r = dc.quat_to_rpy(dc.q_mul(dc.q_inv(cq), q))
    return {'x': pc[0], 'y': pc[1], 'z': pc[2], 'roll': r[0], 'pitch': r[1], 'yaw': r[2]}


def test_mid_check_order():
    g = (0.0, 0.0, 0.0)
    assert dc.mid_check((0.0, 0.008, 0.0), g)[0] == 'side'
    assert dc.mid_check((0.0, 0.002, math.radians(1)), g)[0] == 'turn'
    assert dc.mid_check((-0.02, 0.002, 0.0), g)[0] == 'along'
    assert dc.mid_check((-0.005, 0.002, 0.001), g)[0] == 'ok'


@pytest.mark.parametrize('lat0,th0', [(0.02, 0.0), (-0.03, 1.0), (0.04, 0.0)])
def test_side_fix_at_mid_then_straight_entry(lat0, th0):
    """중간점(테이블 밖)에서 옆 2~4 cm: 줄 따라 20 cm 빠졌다 다시 오기를 최대 3번 → 5 mm 안,
    그다음 최종까지 30 cm 는 3° 한도로 거의 직진 → 옆 ±3 mm·0.5° 안 (끝에서 몸을 틀 일이 없음)."""
    final, s_mid = (0.30, 0.0, 0.0), 0.30
    p = (0.0, lat0, math.radians(th0))
    for _ in range(3):
        if abs(dc.lane_offset(p, final)[1]) < 0.005:
            break
        p = sim_lane(p, final, -0.03, stop_at=s_mid + 0.20)
        p = sim_lane(p, final, 0.03, stop_at=s_mid)
    assert abs(dc.lane_offset(p, final)[1]) < 0.005
    worst = 0.0
    for _ in range(4000):
        remain, lat, dth = dc.lane_offset(p, final)
        if remain <= 0:
            break
        worst = max(worst, abs(math.degrees(dth)))
        v, w = dc.lane_cmd(p, final, 0.03, steer_max_deg=3.0)
        p = dc.se2(p[0] + v * math.cos(p[2]) * 0.02, p[1] + v * math.sin(p[2]) * 0.02, p[2] + w * 0.02)
    _, lat, dth = dc.lane_offset(p, final)
    assert abs(lat) < 0.003 and abs(math.degrees(dth)) < 0.5 and worst < 1.5


def test_launch_mux_option_for_dock_only():
    """도킹만 시험 (D105): mux:=true 면 robot.launch 와 같은 twist_mux 설정·출력 + wheel_guard 팔 잠금 끔."""
    x = open(os.path.join(ROOT, 'mobile_robot_docking', 'launch', 'docking.launch.xml')).read()
    assert '<arg name="mux" default="false"/>' in x                     # 기본은 robot 과 같이 (twist_mux 하나만)
    g = x.split('<group if="$(var mux)">')[1].split('</group>')[0]
    assert 'mobile_robot_safety)/config/twist_mux.yaml' in g and '<remap from="cmd_vel_out" to="/cmd_vel"/>' in g
    assert '<param name="use_arm" value="false"/>' in g
    # wheel_guard 는 멈춤 잠금 ON 으로 시작 → 음성 노드 대신 한 번만 풀어 줌 (12-15 실기: 안 풀어서 바퀴가 안 움직임)
    assert '/robot/stop_lock std_msgs/msg/Bool' in g and "'{data: false}'" in g and '--once' in g and 'transient_local' in g


# ---------- C++ 전환 (D107) ----------
def test_cpp_golden_is_up_to_date():
    """C++ gtest 가 읽는 정답 파일이 지금 파이썬 결과와 같음 (파이썬을 바꾸면 python3 tests/dock_golden.py)."""
    sys.path.insert(0, os.path.dirname(__file__))
    import dock_golden
    with open(dock_golden.OUT) as f:
        assert f.read() == dock_golden.text()


def test_cpp_package_installs_nodes_and_fallbacks():
    c = open(os.path.join(ROOT, 'mobile_robot_docking', 'CMakeLists.txt')).read()
    for n in ('dock_teach', 'dock_assembly', 'odom_tf_relay'):
        assert not os.path.exists(os.path.join(ROOT, 'mobile_robot_docking', 'scripts', n + '_py'))   # 되돌리기는 12-17 지움
        assert n in c
    assert 'EXECUTABLE marker_watch' in c                       # 마커 보기 C++ 컴포넌트 (12-17)
    assert 'scripts/dock_make_config' in c and 'ament_python_install_package' in c
    x = open(os.path.join(ROOT, 'mobile_robot_docking', 'package.xml')).read()
    assert '<build_type>ament_cmake</build_type>' in x


def test_ramp_speed_starts_gently_and_slows_near_end():
    """D111 핑키 식: 출발은 가속 제한, 끝은 남은 거리 비례, 최고 v_max, 가장 느려도 v_min."""
    v, xs = 0.0, []
    for _ in range(200):
        v = dc.ramp_speed(v, 0.5, 0.08, 0.02)
        xs.append(v)
    assert xs[0] == pytest.approx(0.012)                       # 첫 틱 = 굴러가는 최저
    assert max(b - a for a, b in zip(xs, xs[1:])) <= 0.15 * 0.02 + 1e-12
    assert xs[-1] == pytest.approx(0.08)
    assert dc.ramp_speed(0.08, 0.01, 0.08, 0.02) == pytest.approx(0.012 + 1.2 * 0.01)
    assert dc.ramp_speed(0.08, -0.01, 0.08, 0.02) == pytest.approx(0.012)
    assert dc.ramp_speed(0.0, 0.5, 0.01, 0.02) == pytest.approx(0.01)   # v_max 가 v_min 보다 작으면 v_max


def test_ramp_turn_signs_and_limits():
    assert dc.ramp_turn(0.0, 1.0, 0.3, 0.02) == pytest.approx(0.05)     # 처음엔 최저
    assert dc.ramp_turn(0.29, 1.0, 0.3, 0.02) == pytest.approx(0.3)
    assert dc.ramp_turn(0.2, -1.0, 0.3, 0.02) == pytest.approx(-0.05)   # 넘어가서 방향 바뀌면 0 에서 다시
    assert dc.ramp_turn(0.3, 0.04, 0.3, 0.02) == pytest.approx(0.06)    # 남은 각 비례


def test_goal_from_marker_th_matches_full_when_heading_is_right():
    """방향을 맞게 주면 마커 방향으로 구한 것과 같고, 틀린 방향은 위치에 '거리 × 각' 만큼만 (D114)."""
    cq = dc.camera_quat(36.0)
    cam = [0.13, 0.0, 0.61]
    now = {'x': 0.03, 'y': -0.12, 'z': 0.45, 'roll': 3.0, 'pitch': 0.1, 'yaw': 0.2}
    taught = {'x': 0.0, 'y': -0.10, 'z': 0.42, 'roll': 3.05, 'pitch': 0.05, 'yaw': 0.15}
    odom = dc.se2(1.0, 2.0, 0.3)
    full = dc.goal_from_marker(odom, now, taught, cam, cq)
    held = dc.goal_from_marker_th(odom, now, taught, cam, cq, full[2])
    assert held == pytest.approx(full, abs=1e-12)


def test_ramp_speed_j_slows_gently_when_v_max_drops():
    """D122: 최고 속도가 0.15 → 0.075 로 바뀌어도 한 틱에 뚝 떨어지지 않고 가속·jerk 한도로 서서히."""
    v, a, vs = 0.15, 0.0, []
    for _ in range(200):
        v, a = dc.ramp_speed_j(v, a, 0.5, 0.075, 0.02, accel=0.15, jerk=0.5)
        vs.append(v)
    assert vs[0] > 0.149
    assert max(p - q for p, q in zip(vs, vs[1:])) <= 0.15 * 0.02 + 1e-12
    assert vs[-1] == pytest.approx(0.075, abs=2e-4)
