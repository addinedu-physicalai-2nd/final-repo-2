"""설정 파일(config/*.yaml) 값이 노드가 선언한 파라미터와 이름·타입이 맞는지.

ROS 는 선언한 기본값이 실수(30.0)인데 파일에 정수(30)가 오면 노드가 켜지다 죽는다 → 미리 잡는다.
"""
import ast
import pathlib

import yaml

ROOT = pathlib.Path(__file__).parent.parent
NODES = {   # 노드 이름 → 파일 (12-17: 실제로 도는 C++ 노드 기준. 예전 파이썬 되돌리기 노드는 지움)
    'mission_node': ROOT / 'mobile_robot_mission/src/mission_node.cpp',
    'approach_node': ROOT / 'mobile_robot_approach/src/approach_node.cpp',
}
CPP_T = {'double': float, 'bool': bool, 'int64_t': int, 'int': int, 'std::string': str, 'std::vector<std::string>': list,
         'std::vector<double>': list}


def declared(path):
    """p('이름', 기본값) / declare_parameter('이름', 기본값) → {이름: 기본값 타입}. C++ 는 declare_parameter<T>("이름", …)."""
    if path.suffix == '.cpp':
        return declared_cpp(path.read_text())
    out = {}
    for n in ast.walk(ast.parse(path.read_text())):
        if isinstance(n, ast.Call) and len(n.args) >= 2 and isinstance(n.args[0], ast.Constant) \
                and isinstance(n.args[0].value, str):
            f = n.func
            name = f.id if isinstance(f, ast.Name) else getattr(f, 'attr', '')
            if name in ('p', 'declare_parameter'):
                try:
                    out[n.args[0].value] = type(ast.literal_eval(n.args[1]))
                except ValueError:
                    out[n.args[0].value] = None          # 상수(geo.CAM_X 등): 타입은 아래에서 따로
    return out


def declared_cpp(src):
    import re
    out = {}
    for t, name in re.findall(r'declare_parameter<([\w:<> ]+?)>\(\s*"(\w+)"', src):
        out[name] = CPP_T.get(t.strip())
    for name, v in re.findall(r'declare_parameter\(\s*"(\w+)"\s*,\s*([^,)]+)', src):
        if name in out:
            continue
        v = v.strip()
        out[name] = (bool if v in ('true', 'false') else float if re.fullmatch(r'-?\d+\.\d*', v) else
                     int if re.fullmatch(r'-?\d+', v) else str if v.startswith('"') or v.startswith('std::string') else None)
    return out


def test_bringup_params_match_nodes():
    cfg = yaml.safe_load((ROOT / 'mobile_robot_bringup/config/mobile_robot.yaml').read_text())
    common = cfg.get('/**', {}).get('ros__parameters', {})
    bad = []
    for node, path in NODES.items():
        decl = declared(path)
        params = dict(common, **cfg.get(node, {}).get('ros__parameters', {}))
        for k, v in params.items():
            if k in common and k not in decl:
                continue                                  # /** 값은 쓰는 노드만 씀
            if k not in decl:
                bad.append(f'{node}: {k} 선언 안 됨')
            elif decl[k] is not None and type(v) is not decl[k]:
                bad.append(f'{node}: {k} 타입 {type(v).__name__} ≠ 선언 {decl[k].__name__}')
    assert not bad, bad


def test_values_unchanged_from_launch():
    """yaml 로 옮기기 전 robot.launch 기본값과 같은지 (2026-12-02 옮김, 동작 변화 없음)."""
    cfg = yaml.safe_load((ROOT / 'mobile_robot_bringup/config/mobile_robot.yaml').read_text())
    m = cfg['mission_node']['ros__parameters']
    assert (m['take_timeout'], m['grasp_min'], m['pull_delta'], m['cur_delta']) == (30.0, 48.2, 0.6, 25)
    assert m['camera_x'] == -0.25                              # 손 카메라 (12-02 부터 카메라별)
