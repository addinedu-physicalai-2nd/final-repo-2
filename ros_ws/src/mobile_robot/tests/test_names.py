"""이름이 어긋난 경우를 미리 잡는다 (패키지를 나누거나 이름을 바꾼 뒤 특히).

1) 다른 모듈의 함수를 부르는데 그 함수가 없는 경우 (정리하다 지운 load_calib 같은)
2) launch 가 부르는 실행 이름이 그 패키지 setup.py 에 없는 경우
3) package.xml 이름 = 폴더 이름, 파이썬 모듈 폴더·resource 표시 파일이 있는지
"""
import ast
import importlib
import pathlib
import re

ROOT = pathlib.Path(__file__).parent.parent
PKGS = sorted(p for p in ROOT.glob('mobile_robot*') if (p / 'package.xml').exists())


def _imports(tree, pkg):
    """모듈 이름 별칭 → 'mobile_robot_x.mod' (from . import mod / from mobile_robot_x import mod)."""
    mods = {}
    for n in ast.walk(tree):
        if not isinstance(n, ast.ImportFrom):
            continue
        base = pkg if (n.level == 1 and n.module is None) else n.module
        if n.level > 1 or not base or not base.startswith('mobile_robot'):
            continue
        for al in n.names:
            full = f'{base}.{al.name}'
            if importlib.util.find_spec(base) and _is_module(full):
                mods[al.asname or al.name] = full
    return mods


def _is_module(name):
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError):
        return False


def test_module_attributes_exist():
    missing = []
    for pkg_dir in PKGS:
        for f in (pkg_dir / pkg_dir.name).glob('*.py'):
            tree = ast.parse(f.read_text())
            mods = _imports(tree, pkg_dir.name)
            for n in ast.walk(tree):
                if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id in mods:
                    m = importlib.import_module(mods[n.value.id])
                    if not hasattr(m, n.attr):
                        missing.append(f'{pkg_dir.name}/{f.name}: {n.value.id}.{n.attr}')
    assert not missing, missing


def _top_names(path):
    """파일을 import 하지 않고(ROS 없이) 맨 위에 정의된 이름들."""
    names = set()
    for n in ast.parse(path.read_text()).body:
        if isinstance(n, (ast.FunctionDef, ast.ClassDef)):
            names.add(n.name)
        elif isinstance(n, ast.Assign):
            names |= {t.id for t in ast.walk(n) if isinstance(t, ast.Name)}
        elif isinstance(n, (ast.Import, ast.ImportFrom)):
            names |= {(al.asname or al.name).split('.')[0] for al in n.names}
    return names


def test_from_imports_exist():
    """from mobile_robot_x.mod import a, b → a, b 가 그 파일에 정말 있는지."""
    missing = []
    for pkg_dir in PKGS:
        for f in (pkg_dir / pkg_dir.name).glob('*.py'):
            for n in ast.walk(ast.parse(f.read_text())):
                if isinstance(n, ast.ImportFrom) and n.level == 0 and n.module and n.module.startswith('mobile_robot') \
                        and n.module.count('.') == 1 and not n.module.endswith(('.msg', '.action')):
                    pkg, mod = n.module.split('.')
                    target = ROOT / pkg / pkg / f'{mod}.py'
                    if not target.exists():
                        missing.append(f'{f.name}: {n.module} 파일 없음')
                        continue
                    have = _top_names(target)
                    missing += [f'{f.name}: {n.module}.{al.name}' for al in n.names if al.name not in have]
    assert not missing, missing


def entry_points(pkg_dir):
    """실행 파일 이름: 파이썬(setup.py console_scripts) + C++(CMakeLists add_executable, install PROGRAMS scripts/…). 12-10 C++ 전환."""
    s = (pkg_dir / 'setup.py').read_text() if (pkg_dir / 'setup.py').exists() else ''
    names = set(re.findall(r"'(\w+) = ", s))
    cm = (pkg_dir / 'CMakeLists.txt').read_text() if (pkg_dir / 'CMakeLists.txt').exists() else ''
    names |= set(re.findall(r'add_executable\((\w+)', cm))
    names |= set(re.findall(r'rclcpp_components_register_node\([^)]*EXECUTABLE (\w+)', cm))   # 컴포넌트 (12-17 marker_watch)
    for block in re.findall(r'install\(PROGRAMS([^)]*)\)', cm):
        names |= {pathlib.Path(f).name for f in re.findall(r'(scripts/[\w.]+)', block)}
    return names


def launch_execs(text):
    """(패키지, 실행 이름). exec="$(var x)" 면 같은 파일의 <arg name="x" default="…"> 로 풂."""
    args = dict(re.findall(r'<arg name="(\w+)" default="([^"]*)"', text))
    out = []
    for pkg, exe in re.findall(r'pkg="([^"]+)" exec="([^"]+)"', text):
        m = re.fullmatch(r'\$\(var (\w+)\)', exe)
        out.append((pkg, args.get(m.group(1), exe) if m else exe))
    return out


def test_launch_execs_exist():
    ours = {p.name: entry_points(p) for p in PKGS}
    bad = []
    for lf in ROOT.glob('mobile_robot*/launch/*.xml'):
        for pkg, exe in launch_execs(lf.read_text()):
            if pkg.startswith('mobile_robot') and exe not in ours.get(pkg, set()):
                bad.append(f'{lf.name}: {pkg} {exe}')
        for pkg in re.findall(r'find-pkg-share (\w+)', lf.read_text()):
            if pkg.startswith('mobile_robot') and pkg not in ours:
                bad.append(f'{lf.name}: find-pkg-share {pkg}')
    assert not bad, bad
    assert 'wheel_guard_py' not in ours['mobile_robot_safety']      # 되돌리기용 파이썬은 12-17 지움 (C++ 실기 확인 끝)


def test_package_layout():
    bad = []
    for p in PKGS:
        name = re.search(r'<name>(\w+)</name>', (p / 'package.xml').read_text()).group(1)
        if name != p.name:
            bad.append(f'{p.name}: package.xml 이름 {name}')
        if (p / 'setup.py').exists() and 'packages=[package_name]' in (p / 'setup.py').read_text():
            if f"package_name = '{p.name}'" not in (p / 'setup.py').read_text():
                bad.append(f'{p.name}: setup.py package_name')
            for need in (p / p.name / '__init__.py', p / 'resource' / p.name, p / 'setup.cfg'):
                if not need.exists():
                    bad.append(f'{p.name}: {need.relative_to(ROOT)} 없음')
        for dep in re.findall(r'<exec_depend>(mobile_robot\w*)</exec_depend>', (p / 'package.xml').read_text()):
            if not (ROOT / dep / 'package.xml').exists():
                bad.append(f'{p.name}: 없는 패키지에 의존 {dep}')
    assert not bad, bad


def test_two_cameras_do_not_share_topics():
    """인식 노드가 둘(앞·손 카메라)이라, 코드에 박힌 토픽·서비스를 launch 에서 서로 다른 이름으로 돌렸는지."""
    import xml.etree.ElementTree as ET
    fixed = ['/person/target', '/person/wrists', '/person/debug_image/compressed', '/camera/image/compressed',
             '/person/select', '/person/reset']
    root = ET.parse(ROOT / 'mobile_robot_bringup/launch/robot.launch.xml').getroot()
    nodes = [n for n in root.iter('node') if n.get('exec') == 'raised_hand_node']
    assert {n.get('name') for n in nodes} == {'front_camera_node', 'hand_camera_node'}
    seen = {}
    for n in nodes:
        remap = {r.get('from'): r.get('to') for r in n.findall('remap')}
        for t in fixed:
            seen.setdefault(remap.get(t, t), []).append(n.get('name'))
    assert all(len(v) == 1 for v in seen.values()), seen
    assert seen['/person/target'] == ['front_camera_node'] and seen['/person/wrists'] == ['hand_camera_node']
