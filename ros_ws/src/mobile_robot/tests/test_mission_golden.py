"""임무 정답 파일(mobile_robot_mission/test/mission_golden.json)이 지금 파이썬과 같은지 + C++ 노드가 파이썬과 같은 파라미터·이름을 쓰는지 (12-14).
다시 만들기: python3 tests/mission_golden.py"""
import ast
import json
import pathlib
import re

ROOT = pathlib.Path(__file__).parent.parent


def test_golden_file_matches_python():
    import mission_golden
    with open(mission_golden.OUT, encoding='utf-8') as f:
        saved = json.load(f)
    assert saved == json.loads(mission_golden.dump(mission_golden.build())), '정답이 낡음 → python3 tests/mission_golden.py'
    results = {s['cfg']['kind'] + ':' + s['result'] for s in saved['scenarios']}
    assert {f'{k}:{r}' for k in ('fetch', 'store', 'recover') for r in ('DONE', 'FAILED', 'STOPPED')} <= results
    events = {e['args'][1] for s in saved['scenarios'] for e in s['trace'] if e['fn'] == 'event'}
    assert {'손 높이로 내밂', '기본 높이로 내밂', '당김 감지 → 놓음', '잡던 것을 놓고 home'} <= events
    got = {w['got'] for w in saved['node']['wait_take']}
    assert {'pull', 'confirm', 'cancel', 'hot', 'slip', 'timeout'} <= got


def test_golden_does_not_leak_fake_time():
    """정답을 만든 뒤에도 fetch_mission·mission_node 의 time 은 진짜 (다른 시험이 가짜 시계를 쓰지 않게)."""
    import time
    import mission_golden
    mission_golden.build()
    from mobile_robot_mission import fetch_mission as fm
    from mobile_robot_mission import mission_node as mn
    assert fm.time is time and mn.time is time


def test_cpp_node_declares_python_params():
    """launch·mobile_robot.yaml 은 이름으로 파라미터를 넘김 → C++ 가 파이썬의 파라미터를 같은 이름·타입으로 받아야 그대로 바꿔 끼움."""
    py = {}
    for n in ast.walk(ast.parse((ROOT / 'mobile_robot_mission/mobile_robot_mission/mission_node.py').read_text())):
        if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'p' and n.args and isinstance(n.args[0], ast.Constant):
            v = n.args[1]
            try:
                py[n.args[0].value] = type(ast.literal_eval(v)).__name__
            except ValueError:
                py[n.args[0].value] = 'float'            # geo.CAM_X
    cpp_src = (ROOT / 'mobile_robot_mission/src/mission_node.cpp').read_text()
    cpp = {name: t for t, name in re.findall(r'declare_parameter<([\w:<>]+)>\("(\w+)"', cpp_src)}
    cpp['policy_slots'] = 'str'                            # dynamic_typing (launch 가 숫자로 바꿔도 받음)
    cpp.pop('seq_file', None)                              # C++ 만: 팔 경로 파일 (12-17 저장소 config, 파이썬은 SEQ_FILE 상수)
    cpp.pop('take_wait', None)                             # C++ 만: 트레이 받기 confirm 기다림 (12-19 TakeMission, 파이썬엔 없음)
    tmap = {'bool': 'bool', 'double': 'float', 'std::string': 'str', 'int64_t': 'int', 'std::vector<std::string>': 'list',
            'std::vector<double>': 'list'}
    assert set(py) == set(cpp), set(py) ^ set(cpp)
    assert {k: tmap.get(cpp[k], cpp[k]) for k in py} == py


def test_cpp_node_keeps_names():
    src = (ROOT / 'mobile_robot_mission/src/mission_node.cpp').read_text()
    for name in ('"/mission/request"', '"/mission/state"', '"/robot/say"', '"/robot/event"', '"/cmd_vel_mission"', '"/odom"',
                 '"/person/wrists"', '"/front/person/wrists"', '"/handover/record"', '"/arm/state"', '"/cmd_vel_mux/active"',
                 '"/arm/run"', '"/arm/stop"', '"/arm/home"', '"/policy/run"', '"/follow/enable"', '"/omx/joint_states"',
                 '"/omx/dynamic_joint_states"', '"/scan_filtered"', '"base_link"', 'transient_local'):
        assert name in src, name
    lx = (ROOT / 'mobile_robot_bringup/launch/robot.launch.xml').read_text()
    assert '<arg name="mission_node" default="mission_node"/>' in lx and 'exec="$(var mission_node)"' in lx
