"""go_area 경로 판단 (ROS 없음, D125). 노드(go_area)는 이걸 부르기만 함.

경유점(node5·node6 같은 방향 없는 자리): 좁은 문·U턴 앞이라 Nav2 가 그 부근을 지나갈 땐 반드시 그 점을 찍고 가야 함 (사용자 12-16).
→ Nav2 planner 로 한 번 경로를 받아, 경로가 경유점에서 via_radius 안으로 지나가면 경로 순서대로 그 점을 넣어
  NavigateThroughPoses (Nav2 의 '여러 점을 서지 않고 지나가기') 로 보냄. 안 지나가면 NavigateToPose 하나.
비교: Open-RMF nav graph·Nav2 Route Server(Kilted~) 는 길(edge)까지 그래프로 정함. 우리는 자리가 적고 Jazzy 라
      'Nav2 가 고른 길 + 꼭 찍을 점' 만 둠 (길 그래프를 손으로 관리하지 않음).
"""
import math
import re

import yaml


def load_areas(path):
    """areas.yaml → {이름: {'x','y', 있으면 'yaw','dock'}}"""
    d = yaml.safe_load(open(path))
    return d['nodes']


def split_areas(nodes):
    """(목적지들 = 방향 있음, 경유점들 = 방향 없음)"""
    goals = {k: v for k, v in nodes.items() if 'yaw' in v}
    vias = {k: v for k, v in nodes.items() if 'yaw' not in v}
    return goals, vias


def _closest(path, x, y):
    """경로 점들 중 (x, y) 와 가장 가까운 (번호, 거리)"""
    best_i, best_d = -1, float('inf')
    for i, (px, py) in enumerate(path):
        d = math.hypot(px - x, py - y)
        if d < best_d:
            best_i, best_d = i, d
    return best_i, best_d


def pick_vias(path, vias, start, radius=1.5, skip=0.6, goal=None):
    """경로가 radius 안으로 지나가는 경유점 이름을 경로 순서대로.
    출발점이나 목적지가 그 점에서 skip 안이면 뺌 (이미 거기 있거나 바로 옆이 목적지)."""
    if not path:
        return []
    hits = []
    for name, v in vias.items():
        i, d = _closest(path, v['x'], v['y'])
        if d > radius:
            continue
        if math.hypot(start[0] - v['x'], start[1] - v['y']) < skip:
            continue
        if goal is not None and math.hypot(goal[0] - v['x'], goal[1] - v['y']) < skip:
            continue
        hits.append((i, name))
    return [n for _, n in sorted(hits)]


def through_poses(names, vias, goal):
    """경유점들 + 목적지 → [(x, y, yaw)]. 경유점 방향 = 다음 점을 향함 (진행 방향)."""
    pts = [(vias[n]['x'], vias[n]['y']) for n in names] + [(goal['x'], goal['y'])]
    out = []
    for k, (x, y) in enumerate(pts[:-1]):
        nx, ny = pts[k + 1]
        out.append((x, y, math.atan2(ny - y, nx - x)))
    out.append((goal['x'], goal['y'], goal['yaw']))
    return out


def yaw_to_quat(yaw):
    """(z, w) — 바닥 위 회전만"""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def bt_with_pass_radius(xml, radius):
    """Nav2 기본 navigate_through_poses BT 에서 RemovePassedGoals 의 radius 만 바꿈.
    기본 0.7 m = 경유점에 0.7 m 만 다가가도 '지남' 으로 지우고 다음 점으로 곧장 감 → 좁은 문·U턴에서 모서리를 자를 수 있음.
    설치된 Nav2 파일을 그대로 쓰고 이 값 하나만 바꿈 (버전이 달라도 나머지는 그 버전 그대로)."""
    pat = re.compile(r'(<RemovePassedGoals\b[^>]*\bradius=")([^"]*)(")')
    out, n = pat.subn(lambda m: m.group(1) + f'{radius:g}' + m.group(3), xml)
    if n != 1:
        raise ValueError(f'RemovePassedGoals radius 를 {n}곳에서 찾음 (1곳이어야 함)')
    return out


def mean_pose(poses):
    """[(x, y, yaw)] 평균 (각은 원 평균)"""
    n = len(poses)
    x = sum(p[0] for p in poses) / n
    y = sum(p[1] for p in poses) / n
    yaw = math.atan2(sum(math.sin(p[2]) for p in poses), sum(math.cos(p[2]) for p in poses))
    return x, y, yaw


def set_area(text, name, x, y, yaw, note=''):
    """areas.yaml 글에서 name 줄만 새 자리로 (다른 줄·주석은 그대로). dock 같은 다른 값은 남김. 없으면 nodes: 끝에 추가."""
    lines = text.splitlines(keepends=True)
    pat = re.compile(r'^(\s+)' + re.escape(name) + r':\s*\{([^}]*)\}')
    new_vals = f'x: {x:.3f}, y: {y:.3f}, yaw: {yaw:.3f}'
    for i, line in enumerate(lines):
        m = pat.match(line)
        if m:
            keep = [kv.strip() for kv in m.group(2).split(',') if kv.strip() and kv.split(':')[0].strip() not in ('x', 'y', 'yaw')]
            vals = ', '.join([new_vals] + keep)
            lines[i] = f'{m.group(1)}{name}: {{{vals}}}' + (f'   # {note}' if note else '') + '\n'
            return ''.join(lines)
    out = ''.join(lines)
    if not out.endswith('\n'):
        out += '\n'
    return out + f'  {name}: {{{new_vals}}}' + (f'   # {note}' if note else '') + '\n'
