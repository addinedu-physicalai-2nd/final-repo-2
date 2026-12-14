"""이리 와 정답 파일(mobile_robot_approach/test/approach_golden.json)이 지금 파이썬과 같은지 + C++ 노드가 파이썬과 같은 파라미터를 선언하는지 (12-10).
다시 만들기: python3 tests/approach_golden.py"""
import ast
import json
import pathlib
import re

import approach_golden

ROOT = pathlib.Path(__file__).parent.parent


def test_golden_file_matches_python():
    with open(approach_golden.OUT, encoding='utf-8') as f:
        saved = json.load(f)
    assert saved == json.loads(approach_golden.dump(approach_golden.build())), '정답이 낡음 → python3 tests/approach_golden.py'
    states = {o['state'].split()[0] for f in saved['follows'] for o in f['steps']}
    assert {'APPROACH', 'ARRIVED', 'BLOCKED', 'NO_TARGET', 'TURN_ONLY'} <= states
    assert any(s['person'] is None for s in saved['scenes']) and any(s['person'] for s in saved['scenes'])


def test_cpp_node_declares_same_params_as_python():
    """robot.launch·설정 파일은 이름으로 파라미터를 넘김 → C++ 노드가 파이썬과 같은 이름·타입을 받아야 그대로 바꿔 끼울 수 있음."""
    py = {}
    for n in ast.walk(ast.parse((ROOT / 'mobile_robot_approach/mobile_robot_approach/approach_node.py').read_text())):
        if isinstance(n, ast.Call) and getattr(n.func, 'id', getattr(n.func, 'attr', '')) == 'p' and n.args \
                and isinstance(n.args[0], ast.Constant):
            py[n.args[0].value] = type(ast.literal_eval(n.args[1])).__name__
    cpp_src = (ROOT / 'mobile_robot_approach/src/approach_node.cpp').read_text()
    cpp = {name: t for t, name in re.findall(r'declare_parameter<([\w:<>]+)>\("(\w+)"', cpp_src)}
    tmap = {'bool': 'bool', 'double': 'float', 'std::string': 'str', 'std::vector<std::string>': 'list'}
    assert set(py) == set(cpp), (set(py) ^ set(cpp))
    assert {k: tmap[v] for k, v in cpp.items()} == py


# 한 번만 오기 (D78): 파이썬·C++ 가 같은 표로 시험 (C++ 는 test_approach_core.cpp 의 SessionTable)
SESSION_TABLE = [   # (시각, 상태 종류, 회전, 기대)
    (0.5, 'NO_TARGET', 0.0, ''), (3.0, 'APPROACH', 0.1, ''), (4.0, 'ARRIVED', 0.05, ''),
    (4.5, 'APPROACH', 0.05, ''), (5.0, 'ARRIVED', 0.04, ''), (6.9, 'ARRIVED', 0.02, ''), (7.0, 'ARRIVED', 0.01, 'arrived'),
]


def test_session_arrives_after_align_or_2s():
    from mobile_robot_approach.smooth import ApproachSession
    s = ApproachSession()
    s.start(0.0)
    for t, k, a, want in SESSION_TABLE:
        assert s.update(t, k, a) == want, (t, k)
    s.start(10.0)
    assert s.update(10.1, 'ARRIVED', 0.0) == 'arrived'           # 방향이 이미 맞으면 바로 끝


def test_session_not_found_and_lost():
    from mobile_robot_approach.smooth import ApproachSession
    s = ApproachSession()
    s.start(0.0)
    assert s.update(9.9, 'NO_TARGET', 0.0) == '' and s.update(10.1, 'NO_TARGET', 0.0) == 'not_found'
    s.start(0.0)
    assert s.update(1.0, 'APPROACH', 0.1) == '' and s.update(3.9, 'NO_TARGET', 0.0) == ''
    assert s.update(4.1, 'NO_TARGET', 0.0) == 'lost'
