"""팔 노드 정답 파일(mobile_robot_arm/test/arm_golden.json)이 지금 파이썬과 같은지 + C++ 노드가 파이썬과 같은 파라미터를 선언하는지 (12-14).
다시 만들기: python3 tests/arm_golden.py"""
import ast
import json
import pathlib
import re

ROOT = pathlib.Path(__file__).parent.parent


def test_golden_file_matches_python():
    import arm_golden
    with open(arm_golden.OUT, encoding='utf-8') as f:
        saved = json.load(f)
    assert saved == json.loads(arm_golden.dump(arm_golden.build())), '정답이 낡음 → python3 tests/arm_golden.py'
    oks = {(b['cmd'], b['ok']) for s in saved['seqs'] for b in s['begin']}
    assert {(c, ok) for c in ('support', 'done', 'home', 'run') for ok in (True, False)} <= oks
    assert {c['rec'][-1][1] for c in saved['connect']} == {'idle', 'holding', 'stopped'}


def test_cpp_node_declares_python_params():
    """launch 는 이름으로 파라미터를 넘김 → C++ 노드가 파이썬의 파라미터를 같은 이름·타입으로 받아야 그대로 바꿔 끼울 수 있음."""
    py = {}
    for n in ast.walk(ast.parse((ROOT / 'mobile_robot_arm/mobile_robot_arm/arm_node.py').read_text())):
        if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'p' and n.args and isinstance(n.args[0], ast.Constant):
            v = n.args[1]
            py[n.args[0].value] = type(ast.literal_eval(v)).__name__ if isinstance(v, ast.Constant) else 'str'
    cpp_src = (ROOT / 'mobile_robot_arm/src/arm_node.cpp').read_text()
    cpp = {name: t for t, name in re.findall(r'declare_parameter<([\w:<>]+)>\("(\w+)"', cpp_src)}
    tmap = {'bool': 'bool', 'double': 'float', 'std::string': 'str', 'int64_t': 'int'}
    assert set(py) <= set(cpp), set(py) - set(cpp)
    assert {k: tmap[cpp[k]] for k in py} == py
    assert set(cpp) - set(py) == {'seq_file', 'hw_component', 'recover_controllers', 'hw_state_service', 'switch_service'}  # 12-20 다시 켜기                # C++ 만: 경로 파일 (기본 ~/tray_seq.json = 파이썬 core.FILE)


def test_cpp_node_keeps_names():
    """다른 노드가 쓰는 이름 (INTERFACES.md 2-6) 이 C++ 에도 그대로."""
    src = (ROOT / 'mobile_robot_arm/src/arm_node.cpp').read_text()
    for name in ('"/arm/state"', '"/robot/event"', '"/robot/say"', '"/arm/run"', '"/arm/lend"', '"/arm/lend_alive"',
                 '"/omx/joint_states"', '"/omx/dynamixel_hardware_interface/dxl_state"',
                 '"/omx/dynamixel_hardware_interface/set_dxl_torque"',
                 '"/omx/arm_controller/follow_joint_trajectory"', '"/omx/gripper_controller/follow_joint_trajectory"'):
        assert name in src, name
    assert '{"support", "done", "stop", "home"}' in src
    from mobile_robot_arm import topics
    assert topics.ARM_FJT == '/omx/arm_controller/follow_joint_trajectory' and topics.DXL_STATE.endswith('/dxl_state')
