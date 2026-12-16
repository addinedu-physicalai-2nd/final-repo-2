"""팔 ros2_control 4단계 (arm_core·arm_sense·arm_ros): 예전 arm_server 와 같은 규칙인지, ROS 없이."""
import math
import os
import re

from mobile_robot_arm import arm_core as core
from mobile_robot_arm import arm_sense as sense
from mobile_robot_mission.arm_ros import to_waypoints

ROOT = os.path.join(os.path.dirname(__file__), '..')


def Q(pan=0.0, lift=-57.0, grip=58.0):
    return {'shoulder_pan': pan, 'shoulder_lift': lift, 'elbow_flex': 54.6, 'wrist_flex': 40.8, 'wrist_roll': 0.0,
            'gripper': grip}


PICK = [{'q': Q(0)}, {'q': Q(20)}, {'q': Q(30), 'slow': True}, {'q': Q(30, grip=47), 'grip': 'close'}, {'q': Q(10, grip=47)}]


def test_build_and_reverse_match_tray_teach():
    fwd = core.build(PICK)
    assert [q['gripper'] for q, _ in fwd] == [58, 58, 58, core.GRIP_FIRM, core.GRIP_FIRM]
    rev = core.load_path({'pick_driver': PICK}, 'pick_driver', reverse=True, holding=True)
    assert [q['gripper'] for q, _ in rev][:2] == [core.GRIP_FIRM, core.GRIP_FIRM] and rev[-1][0]['gripper'] == 58


def test_plan_stops_arm_then_grips_then_waits():
    cur = Q(0)
    steps = core.plan(cur, core.build(PICK), grip_cmd=58.0, speed=1.0)
    kinds = [s[0] for s in steps]
    assert kinds == ['traj', 'grip', 'wait', 'traj']
    seg = steps[0][1]
    assert seg[-1][0]['shoulder_pan'] == 30 and seg[-1][0]['gripper'] == 58     # 쥐는 점: 그리퍼는 그대로 둔 채 도착
    assert steps[1][1]['gripper'] == core.GRIP_FIRM and steps[1][2] == 0.0          # 그다음 바로 꽉
    assert steps[2][1] == core.GRIP_SETTLE
    times = [t for _, t in seg]
    assert times == sorted(times) and abs(times[1] - times[0] - 1.0) < 1e-6         # 20 단위 / 20 = 1 s
    assert abs(times[2] - times[1] - 2.0) < 1e-6                                   # 천천히 10 단위 / 5 = 2 s


def test_plan_opens_slowly_when_releasing():
    hold = Q(30, grip=core.GRIP_FIRM)
    steps = core.plan(hold, [(dict(hold, gripper=core.GRIP_OPEN), True)], grip_cmd=core.GRIP_FIRM)
    assert [s[0] for s in steps] == ['traj', 'grip', 'wait']
    assert steps[1][2] == core.GRIP_OPEN_SEC


def test_wrap_and_limits_and_direct_range():
    assert core.wrap_risk(Q(95), Q(-95))                                           # 경계를 넘음
    assert not core.wrap_risk(Q(0), Q(90))
    assert core.check_limits([(Q(99.9), False)]) == []                     # pan 은 정면(100)까지 (D26)
    assert core.check_limits([(Q(104.5), False)]) == ['shoulder_pan']
    d = {'give_grid': [{'q': Q(90)}, {'q': Q(95)}]}
    ok, err = core.direct_path(d, Q(0), [({m: Q(93)[m] for m in core.ARM}, None, True)], grip_cmd=10.0)
    assert err == '' and ok[0][0]['gripper'] == 10.0
    bad, err = core.direct_path(d, Q(0), [({m: Q(93, lift=0)[m] for m in core.ARM}, None, True)], grip_cmd=10.0)
    assert bad is None and '범위 밖' in err


def test_home_path_held_tool_only_goes_back_through_pick():
    d = {'pick_driver': PICK, 'release': [{'q': Q(30)}, {'q': Q(0)}]}
    path, err = core.home_path(d, Q(10), grip_cmd=core.GRIP_FIRM)
    assert err == '' and path[-1][0]['shoulder_pan'] == 0
    assert core.home_path(d, Q(0), None) == (None, 'already')
    assert core.home_path(d, Q(60, lift=20), None)[0] is None                      # 찍어 둔 길과 멂 → 거절


def test_sense_parsing_and_signed_load():
    q = sense.parse_joint_states(['joint1', 'gripper_joint_1'], [0.0, math.pi * 0.16])
    assert abs(q['shoulder_pan'] - 0.0) < 0.1 and 'gripper' in q

    class IV:
        def __init__(self, names, vals):
            self.interface_names, self.values = names, vals
    cur, temp = sense.parse_dynamic(['dxl11', 'dxl16', 'joint1'],
                                    [IV(['Present Position', 'Present Load'], [2048, 65500]),
                                     IV(['Present Current', 'Present Temperature'], [-20, 33]), IV(['position'], [0])])
    assert cur == {'shoulder_pan': -36, 'gripper': -20} and temp == 33


def test_mission_waypoints_keep_grip_unless_open():
    w = to_waypoints([{'q': Q(90), 'slow': False}])
    assert len(w[0][0]) == 5 and math.isnan(w[0][1]) and w[0][2] is False
    assert to_waypoints([{'q': Q(90)}], grip='open')[0][1] == 58.0


def test_arm_node_never_uses_torque_dropping_services_and_launch_switch():
    src = open(os.path.join(ROOT, 'mobile_robot_arm/mobile_robot_arm/arm_node.py')).read()
    assert 'set_dxl_data' not in src and 'reboot_dxl' not in src
    lx = open(os.path.join(ROOT, 'mobile_robot_arm/launch/arm.launch.xml')).read()
    assert '<arg name="backend" default="ros2_control"/>' in lx and 'exec="$(var arm_node)"' in lx
    assert '<arg name="arm_node" default="arm_node"/>' in lx              # 기본 C++ (12-14), 되돌리기 arm_node_py
    cpp = open(os.path.join(ROOT, 'mobile_robot_arm/src/arm_node.cpp')).read()
    assert 'set_dxl_data' not in cpp and 'reboot_dxl' not in cpp
    y = open(os.path.join(ROOT, 'mobile_robot_arm_control/config/controllers.yaml')).read()
    # 팔·그리퍼 컨트롤러 따로 (검토 B1): 팔을 멈춰도 그리퍼 목표(꽉)를 '잰 자세'로 바꾸지 않게
    assert 'joints: [joint1, joint2, joint3, joint4, joint5]' in y and 'joints: [gripper_joint_1]' in y
    assert 'gripper_joint_1: {trajectory: 0.0, goal: 0.0}' in y
    assert len(re.findall(r'goal: 0\.0', y)) == 6                     # 도착 허용은 컨트롤러가 안 봄 (중단 → 잰 자세 붙잡기 방지)
    assert "arguments=['arm_controller', 'gripper_controller']" in open(
        os.path.join(ROOT, 'mobile_robot_arm_control/launch/arm_control.launch.py')).read()
    # 멈춤은 팔 목표만 취소 (그리퍼는 계속 쥠), 기다림엔 시간 한계
    assert 'gh.cancel_goal_async()                # 팔만 세움' in src and 't_limit' in src


def test_arm_node_torque_rules_after_field_run():
    """12-07 실기 + 독립 검토: 힘 끄기는 '하나라도 켜짐'이 사라질 때까지 확인, 'Already…' 답은 안 믿음,
    home 이어도 공구를 쥐었으면 힘을 안 뺌, 이름공간 없는 예비 이름은 안 씀 (다른 드라이버와 섞임)."""
    s = open(os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_arm', 'mobile_robot_arm', 'arm_node.py')).read()
    assert 'self.torque_any = bool(m.torque_state) and any(m.torque_state)' in s
    assert 'self.torque_any is False' in s
    assert s.count('not self.holding_tool(') >= 3
    assert "'/dynamixel_hardware_interface/" not in s


def test_pan_reaches_front_only_pan_and_only_give_poses(tmp_path, monkeypatch):
    """D26: ros2_control 에선 pan 만 ±103 (정면 100 + 여유), 나머지는 ±98.5. 바꾸는 건 건넴 자세뿐 (집기 경로는 그대로)."""
    assert core.hard('shoulder_pan') == 103.0 and core.hard('elbow_flex') == 98.5
    q = {'shoulder_pan': 100.0, 'shoulder_lift': -11, 'elbow_flex': 47, 'wrist_flex': 21, 'wrist_roll': 0.5}
    assert core.check_limits([(q, False)]) == []
    assert core.check_limits([(dict(q, shoulder_pan=105.0), False)]) == ['shoulder_pan']
    assert core.check_limits([(dict(q, elbow_flex=100.0), False)]) == ['elbow_flex']
    import importlib.util
    import json
    spec = importlib.util.spec_from_file_location('pan_front', os.path.join(
        os.path.dirname(__file__), '..', 'mobile_robot_arm', 'scripts', 'pan_front.py'))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    d = {'give': [{'q': dict(q, shoulder_pan=97.7)}], 'give_grid': [{'q': dict(q, shoulder_pan=97.0)}, {'q': dict(q, shoulder_pan=50.0)}],
         'pick_driver': [{'q': dict(q, shoulder_pan=97.0)}]}
    f = tmp_path / 'tray_seq.json'
    f.write_text(json.dumps(d))
    monkeypatch.setattr(pf, 'FILE', str(f))
    monkeypatch.setattr('sys.argv', ['pan_front.py', '--apply'])
    pf.main()
    out = json.loads(f.read_text())
    assert out['give'][0]['q']['shoulder_pan'] == 100.0 and out['give_grid'][0]['q']['shoulder_pan'] == 100.0
    assert out['give_grid'][1]['q']['shoulder_pan'] == 50.0 and out['pick_driver'][0]['q']['shoulder_pan'] == 97.0
    monkeypatch.setattr('sys.argv', ['pan_front.py', '--undo'])
    pf.main()
    assert json.loads(f.read_text()) == d


def test_calibration_tools_use_arm_link_and_setup_range():
    """정리(12-07): 보정 도구도 ros2_control 팔로. setup 범위 = give ± 60 (pan·roll ±3), pan 은 정면 한계 안."""
    d = {'give': [{'q': {'shoulder_pan': 100.0, 'shoulder_lift': -11.0, 'elbow_flex': 47.0, 'wrist_flex': 21.0, 'wrist_roll': 0.5}}]}
    cur = dict(d['give'][0]['q'])
    env = core.setup_envelope(d, cur)
    assert env['shoulder_pan'] == (97.0, 103.0) and env['elbow_flex'] == (-13.0, 98.5)
    far = dict(cur, elbow_flex=0.0)
    assert core.direct_path(d, cur, [(far, None, True)], 10.0, setup=True)[0] is not None
    assert core.direct_path(d, cur, [(far, None, True)], 10.0)[1]      # 평소 범위는 give_grid ± 3
    base = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_calibration', 'mobile_robot_calibration')
    for f in ('give_sweep', 'pull_probe', 'reach_measure', 'give_setup'):
        s = open(os.path.join(base, f + '.py')).read()
        assert 'make_call(node)' in s and 'arm_client import send' not in s, f
    act = open(os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_interfaces', 'action', 'ArmRun.action')).read()
    assert '\nbool setup' in act


def test_lend_rules_and_path_slice_for_policy():
    """D40: 정책에 팔 빌려주기 (칸 위에서 holding 일 때만), 경로 일부, 정책 뒤 그리퍼 기억."""
    assert core.lend_refusal('holding', False) == ''
    assert core.lend_refusal('idle', False) and core.lend_refusal('holding', True)
    assert core.lend_refusal('moving_policy', False)
    path = list(range(1, 9))
    assert core.slice_path(path, 1, 3) == [1, 2, 3]                 # 칸 위(3번)까지
    assert core.slice_path(path, 7, 0) == [7, 8]                    # 7번부터 끝까지
    assert core.slice_path(path[::-1], 6, 0) == [3, 2, 1]           # 거꾸로 6번 = 칸 위부터 home
    assert core.lend_grip_cmd(50.0) == core.GRIP_FIRM and core.lend_grip_cmd(56.0) == core.GRIP_OPEN
    assert core.held('holding', 'run', core.GRIP_FIRM) and not core.held('idle', 'run', core.GRIP_FIRM)
    assert core.held('holding', 'policy', core.GRIP_FIRM)
    assert not core.held('holding', 'policy', core.GRIP_OPEN)       # 빈손으로 끝남 → 열린 채로 다시 집기


def test_direct_path_allows_poses_near_taught_slot_paths():
    """D55: 칸 위보다 조금 위처럼 찍어 둔 칸 경로 근처는 계산한 자세로 보낼 수 있음, 그 범위 밖은 여전히 거부."""
    from mobile_robot_arm import arm_core as core
    q = lambda lift: {'shoulder_pan': 0.0, 'shoulder_lift': lift, 'elbow_flex': 0.0, 'wrist_flex': 0.0, 'wrist_roll': 0.0, 'gripper': 50.0}
    d = {'give': [{'q': q(40.0)}], 'pick_slot1': [{'q': q(10.0)}, {'q': q(0.0)}]}
    cur = q(40.0)
    near = {m: v for m, v in q(-2.7).items() if m != 'gripper'}
    far = {m: v for m, v in q(-20.0).items() if m != 'gripper'}
    assert core.direct_path(d, cur, [(near, None, True)], 50.0)[0] is not None      # 0 - 3 = -3 까지
    assert core.direct_path(d, cur, [(far, None, True)], 50.0)[0] is None
