"""vic1 Nav2 설정 = 제조사 원본 그대로인지 (12-17 사용자: 바꿨던 것 모두 되돌림), launch 연결 (D125)."""
import os
import xml.etree.ElementTree as ET
import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')
PARAMS = os.path.join(PKG, 'params', 'nav2_params_vic1.yaml')
# 원본이 있는 컴퓨터(노트북)에서만 원본과 한 줄씩 비교
ORIG = os.path.expanduser('~/vicpinky_ws/src/vic_pinky/vicpinky_navigation/params/nav2_params.yaml')


def _p():
    return yaml.safe_load(open(PARAMS))


def test_speed_chain_sane():
    """제조사 기본 그대로 (12-17). launch 가 끼우는 velocity_smoother 가 최고 속도를 깎지 않는지만."""
    p = _p()
    f = p['controller_server']['ros__parameters']['FollowPath']
    vs = p['velocity_smoother']['ros__parameters']
    assert vs['max_velocity'][0] >= f['max_vel_x']
    assert vs['max_velocity'][2] >= f['max_vel_theta']


def test_whole_nav2_config_present():
    p = _p()
    for k in ('amcl', 'bt_navigator', 'controller_server', 'local_costmap', 'global_costmap',
              'map_server', 'planner_server', 'smoother_server', 'behavior_server',
              'waypoint_follower', 'velocity_smoother'):
        assert k in p, k
    assert p['local_costmap']['local_costmap']['ros__parameters']['footprint'] == \
        '[[0.12, -0.29], [0.12, 0.29], [-0.54, 0.29], [-0.54, -0.29]]'   # D150 실측


def _flat(d, pre=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flat(v, pre + k + '.'))
        else:
            out[pre + k] = v
    return out


C = 'controller_server.ros__parameters.'
LC, GC = 'local_costmap.local_costmap.ros__parameters.', 'global_costmap.global_costmap.ros__parameters.'
CHANGED = {C + 'general_goal_checker.xy_goal_tolerance', C + 'general_goal_checker.yaw_goal_tolerance',
           C + 'FollowPath.xy_goal_tolerance', C + 'FollowPath.transform_tolerance', C + 'FollowPath.critics',
           C + 'FollowPath.BaseObstacle.scale', C + 'FollowPath.ObstacleFootprint.scale',
           LC + 'footprint', GC + 'footprint',
           'amcl.ros__parameters.update_min_a', 'amcl.ros__parameters.update_min_d',
           'behavior_server.ros__parameters.max_rotational_vel', 'behavior_server.ros__parameters.min_rotational_vel',
           'behavior_server.ros__parameters.rotational_acc_lim', GC + 'plugins',
           LC + 'transform_tolerance', GC + 'transform_tolerance'}   # 12-17 밤 D150 / 12-19 costmap transform_tolerance 1.0: 하드웨어(몸 실측)·맵(좁은 통로)에 맞춘 곳만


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
    assert args['nav'] == 'vic1'
    assert args['params_file'] == '$(find-pkg-share mobile_robot_navigation)/params/nav2_params_$(var nav).yaml'
    assert args['cmd_vel_out'] == '/cmd_vel'
    nodes = {n.get('exec'): n for n in root.findall('node') if n.get('exec') not in ('lifecycle_manager', 'go_area_server')}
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
