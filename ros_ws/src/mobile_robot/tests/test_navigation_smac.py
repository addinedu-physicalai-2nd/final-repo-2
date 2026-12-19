"""nav2_params_smac.yaml (Smac Hybrid-A* + RPP, 12-17 밤 D151) — 우리 몸·맵에 맞는 값인지, vic1 과 나머지가 같은지."""
import math
import os

import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')
SMAC = os.path.join(PKG, 'params', 'nav2_params_smac.yaml')
VIC1 = os.path.join(PKG, 'params', 'nav2_params_vic1.yaml')
FOOT = [[0.12, -0.29], [0.12, 0.29], [-0.54, 0.29], [-0.54, -0.29]]   # 실측 (D150)


def _flat(d, pre=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flat(v, pre + k + '.'))
        else:
            out[pre + k] = v
    return out


def test_planner_is_footprint_aware_hybrid():
    p = yaml.safe_load(open(SMAC))
    g = p['planner_server']['ros__parameters']['GridBased']
    assert g['plugin'] == 'nav2_smac_planner::SmacPlannerHybrid'
    assert g['motion_model_for_search'] == 'DUBIN'          # 후진 없음 (뒤 라이다를 믿지 않음)
    # 오프라인 검사(tools/route_feasibility.py): 0.35 는 문 길 실패, 0.20 은 8개 길 모두 됨
    assert 0 < g['minimum_turning_radius'] <= 0.20
    assert g['allow_unknown'] is False
    assert g['downsample_costmap'] is False                 # 5 cm 그대로 (문 여유 6 cm)


def test_costmaps_use_real_body_and_inflation_covers_it():
    p = yaml.safe_load(open(SMAC))
    circ = max(math.hypot(x, y) for x, y in FOOT)          # 0.60: 이보다 작으면 Smac 빠른 충돌 검사가 꺼짐
    for name in ('global_costmap', 'local_costmap'):
        c = p[name][name]['ros__parameters']
        assert yaml.safe_load(c['footprint']) == FOOT, name
        assert c['inflation_layer']['inflation_radius'] >= circ, name
    assert p['global_costmap']['global_costmap']['ros__parameters']['plugins'] == ['static_layer', 'inflation_layer']


def test_rpp_forward_only_no_spin_in_place():
    p = yaml.safe_load(open(SMAC))
    c = p['controller_server']['ros__parameters']
    f = c['FollowPath']
    assert f['plugin'] == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    assert f['allow_reversing'] is False and f['use_rotate_to_heading'] is False   # 제자리 회전 지름 1.2 m > 문
    assert f['use_collision_detection'] is True
    assert f['regulated_linear_scaling_min_speed'] >= 0.1
    vs = p['velocity_smoother']['ros__parameters']
    assert vs['max_velocity'][0] >= f['desired_linear_vel']
    # 끝에서 돌지 않으니 방향 오차는 넉넉히 (마지막 정렬은 go_area approach·도킹이 함)
    assert c['general_goal_checker']['yaw_goal_tolerance'] >= 0.3


def test_rest_same_as_vic1():
    s, v = _flat(yaml.safe_load(open(SMAC))), _flat(yaml.safe_load(open(VIC1)))
    diff = {k for k in set(s) | set(v) if s.get(k) != v.get(k)}
    allowed = ('controller_server.', 'planner_server.ros__parameters.GridBased',
               'global_costmap.global_costmap.ros__parameters.inflation_layer',
               'global_costmap.global_costmap.ros__parameters.footprint_padding',
               'local_costmap.local_costmap.ros__parameters.footprint_padding',
               'velocity_smoother.ros__parameters.max_velocity', 'velocity_smoother.ros__parameters.min_velocity')   # 12-18 smac 만 빠르게
    assert all(k.startswith(allowed) for k in diff), sorted(k for k in diff if not k.startswith(allowed))
