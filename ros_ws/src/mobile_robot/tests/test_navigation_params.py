"""vic1 Nav2 설정 = 제조사 원본 + 정한 변경뿐인지 (팀원 충돌 검사·도착 오차, 속도 1.5배·부드럽게), launch 연결 (D125)."""
import os
import xml.etree.ElementTree as ET
import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')
PARAMS = os.path.join(PKG, 'params', 'nav2_params_vic1.yaml')
# 원본이 있는 컴퓨터(노트북)에서만 원본과 한 줄씩 비교
ORIG = os.path.expanduser('~/vicpinky_ws/src/vic_pinky/vicpinky_navigation/params/nav2_params.yaml')


def _p():
    return yaml.safe_load(open(PARAMS))


def test_team_changes_applied():
    fp = _p()['controller_server']['ros__parameters']
    f = fp['FollowPath']
    assert 'ObstacleFootprint' in f['critics'] and 'BaseObstacle' in f['critics']
    assert f['critics'].count('ObstacleFootprint') == 1
    assert f['ObstacleFootprint.scale'] == 0.02
    assert f['xy_goal_tolerance'] == 0.10
    assert fp['general_goal_checker']['xy_goal_tolerance'] == 0.10


def test_speed_and_smoothing():
    p = _p()
    f = p['controller_server']['ros__parameters']['FollowPath']
    vs = p['velocity_smoother']['ros__parameters']
    assert f['max_vel_x'] == 0.225 and f['max_speed_xy'] == 0.225        # 팀원 0.15 의 1.5배
    assert vs['max_velocity'][0] >= f['max_vel_x']                        # 다듬기가 최고 속도를 깎지 않게
    assert vs['max_velocity'][2] >= f['max_vel_theta']
    assert vs['max_accel'][0] == f['acc_lim_x'] and vs['max_decel'][0] == f['decel_lim_x']   # 계획과 다듬기 한도가 같음
    assert 0 < vs['max_accel'][0] <= 0.4 and -0.5 <= vs['max_decel'][0] < 0   # 빅핑키 bringup 한도(0.4·0.5) 안
    assert vs['feedback'] == 'OPEN_LOOP'
    assert p['amcl']['ros__parameters']['transform_tolerance'] == 2.0


def test_whole_nav2_config_present():
    p = _p()
    for k in ('amcl', 'bt_navigator', 'controller_server', 'local_costmap', 'global_costmap',
              'map_server', 'planner_server', 'smoother_server', 'behavior_server',
              'waypoint_follower', 'velocity_smoother'):
        assert k in p, k
    assert p['local_costmap']['local_costmap']['ros__parameters']['footprint'] == \
        '[[0.35, -0.30], [0.35, 0.30], [-0.35, 0.30], [-0.35, -0.30]]'


def _flat(d, pre=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flat(v, pre + k + '.'))
        else:
            out[pre + k] = v
    return out


CHANGED = {   # 원본과 달라도 되는 곳 (나머지는 원본 그대로)
    'controller_server.ros__parameters.FollowPath.critics',
    'controller_server.ros__parameters.FollowPath.ObstacleFootprint.scale',
    'controller_server.ros__parameters.FollowPath.xy_goal_tolerance',
    'controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance',
    'controller_server.ros__parameters.FollowPath.max_vel_x',
    'controller_server.ros__parameters.FollowPath.max_speed_xy',
    'controller_server.ros__parameters.FollowPath.acc_lim_x',
    'controller_server.ros__parameters.FollowPath.decel_lim_x',
    'controller_server.ros__parameters.FollowPath.acc_lim_theta',
    'controller_server.ros__parameters.FollowPath.decel_lim_theta',
    'velocity_smoother.ros__parameters.feedback',
    'velocity_smoother.ros__parameters.max_velocity',
    'velocity_smoother.ros__parameters.min_velocity',
    'velocity_smoother.ros__parameters.max_accel',
    'velocity_smoother.ros__parameters.max_decel',
    'amcl.ros__parameters.transform_tolerance',      # 와이파이 차선책 (유선 뒤 원래대로)
}


def test_only_listed_changes_vs_original():
    if not os.path.exists(ORIG):
        import pytest
        pytest.skip('제조사 원본 없음 (노트북에서만)')
    o, n = _flat(yaml.safe_load(open(ORIG))), _flat(_p())
    diff = {k for k in set(o) | set(n) if o.get(k) != n.get(k)}
    assert diff == CHANGED, diff ^ CHANGED


def test_launch_defaults_and_smoother_in_chain():
    root = ET.parse(os.path.join(PKG, 'launch', 'navigation.launch.xml')).getroot()
    args = {a.get('name'): a.get('default') for a in root.findall('arg')}
    assert args['params_file'] == '$(find-pkg-share mobile_robot_navigation)/params/nav2_params_vic1.yaml'
    assert args['cmd_vel_out'] == '/cmd_vel'
    nodes = {n.get('exec'): n for n in root.findall('node') if n.get('exec') != 'lifecycle_manager'}
    remap = {k: {r.get('from'): r.get('to') for r in v.findall('remap')} for k, v in nodes.items()}
    # 바퀴 명령은 반드시 다듬기를 거침: controller·behavior → raw → velocity_smoother → 밖
    assert remap['controller_server'] == {'cmd_vel': '/cmd_vel_nav_raw'}
    assert remap['behavior_server'] == {'cmd_vel': '/cmd_vel_nav_raw'}
    assert remap['velocity_smoother'] == {'cmd_vel': '/cmd_vel_nav_raw', 'cmd_vel_smoothed': '$(var cmd_vel_out)'}
    # 수명 관리자: 이름이 안 겹치고, 관리하는 노드가 실제로 켜는 노드와 같음
    lms = [n for n in root.findall('node') if n.get('exec') == 'lifecycle_manager']
    assert sorted(n.get('name') for n in lms) == ['lifecycle_manager_localization', 'lifecycle_manager_navigation']
    managed = set()
    for lm in lms:
        v = [p.get('value') for p in lm.findall('param') if p.get('name') == 'node_names'][0]
        managed |= set(yaml.safe_load(v))
    assert managed == {n.get('name') for n in nodes.values()}
    cm = open(os.path.join(PKG, 'CMakeLists.txt')).read()
    assert 'params' in cm and 'make_nav2_safe' not in cm and 'start_nav' not in cm
