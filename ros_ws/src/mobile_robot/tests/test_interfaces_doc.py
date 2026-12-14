"""docs/INTERFACES.md 가 코드와 어긋나지 않게: 코드에 박힌 토픽·서비스 이름이 문서에 다 있는지.

새 토픽을 만들고 문서에 안 적으면 여기서 실패 → 팀원이 보는 명세가 항상 최신.
"""
import pathlib
import re

import yaml

ROOT = pathlib.Path(__file__).parent.parent
DOC = (ROOT / 'docs/INTERFACES.md').read_text()


def code_names():
    names = set()
    pat = re.compile(r"create_(?:publisher|subscription|service|client)\(\s*\w+,\s*f?'(/[^']+)'")
    for f in ROOT.glob('mobile_robot_*/**/*.py'):
        for n in pat.findall(f.read_text()):
            if '{name}' in n or '{n}' in n:        # arm_bridge·arm_node: f'/arm/{name}' for name in (support, done, stop, home)
                names |= {n.replace('{name}', x).replace('{n}', x) for x in ('support', 'done', 'stop', 'home')}
            else:
                names.add(n)
    cfg = yaml.safe_load((ROOT / 'mobile_robot_safety/config/twist_mux.yaml').read_text())['twist_mux']['ros__parameters']
    names |= {v['topic'] for k in ('topics', 'locks') for v in cfg[k].values()}
    for lf in ROOT.glob('mobile_robot*/launch/*.xml'):     # launch 에서 바꾼 이름
        names |= set(re.findall(r'<remap from="[^"]+" to="(/[^"]+)"', lf.read_text()))
    return names


def test_every_topic_and_service_is_documented():
    missing = sorted(n for n in code_names() if f'`{n}`' not in DOC)
    assert not missing, f'docs/INTERFACES.md 에 없는 이름: {missing}'


def test_main_entry_points_are_marked_stable():
    for n in ('/voice/command', '/robot/stop_lock', '/mission/state', '/cmd_vel'):
        line = next(l for l in DOC.splitlines() if f'`{n}`' in l and '🟢' in l)
        assert line
