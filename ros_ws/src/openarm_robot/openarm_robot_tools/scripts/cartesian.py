#!/usr/bin/env python3
"""저장한 두 자세 사이를 서빙판 수평(기울기)을 유지한 채 Cartesian path 로 이동한다.

  1) 시작 자세(joint goal)로 이동
  2) 시작·목표 자세의 손끝 Pose 를 FK(/compute_fk)로 구함
     기울기(roll·pitch)는 시작 자세 그대로, 수직축 회전(yaw)만 목표 자세에 맞춘다 (--yaw keep 이면 안 돌림)
  3) 경유점: 위로 들기 → (수평 이동하며 yaw 를 나눠서 회전) → 목표 위 → 목표
  4) 직선 경로 계획 → 달성률·방향 차이 확인 → Enter 를 눌러야 실행 (--yes 면 바로)

실행 (bringup 옵션 없음 또는 MuJoCo sim + moveit.launch.py):
  python3 cartesian_move.py --start right_standby --goal right_amr_above
  python3 cartesian_move.py --start right_standby --goal right_amr_above --lift 0.05 --plan-only
  python3 cartesian_move.py --start right_receive --goal right_cart_above --yaw-dir -   # 180° 를 바깥쪽으로
"""
import argparse
import copy
import math
import os

import rclpy
import yaml
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK
from rclpy.node import Node

from openarm_moveit.robot import BASE_FRAME, Arm
from openarm_moveit.utils import MoveGroupHelper, spin_sleep


def load_pose(path, name, side):
    with open(os.path.expanduser(path)) as f:
        pose = (yaml.safe_load(f) or {}).get(name)
    if pose is None:
        raise SystemExit(f"'{name}' 이 {path} 에 없습니다")
    if pose.get('arm') != side:
        raise SystemExit(f"'{name}' 은 {pose.get('arm')} 팔 자세입니다 (지금 {side})")
    return {j: v for j, v in zip(pose['joints'], pose['positions']) if 'finger' not in j}


def qmul(a, b):
    """Hamilton 곱 (x, y, z, w 튜플)."""
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_of(o):
    return (o.x, o.y, o.z, o.w)


def axes_of(q):
    """손끝 프레임의 x, y, z 축 (베이스 좌표)."""
    x, y, z, w = q
    return {'x': (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)),
            'y': (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)),
            'z': (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))}


def flat_axis(q):
    """수평에 가장 가까운 손끝 축 이름 — 그 축의 수평 방향으로 '향하는 방향(heading)'을 잰다.
    (오일러 yaw 는 손끝 축 하나가 수직에 가까우면(짐벌락) 의미가 없어서 쓰지 않는다)"""
    ax = axes_of(q)
    return min(ax, key=lambda k: abs(ax[k][2]))


def heading(q, k):
    v = axes_of(q)[k]
    return math.atan2(v[1], v[0])


def rotz(q, ang):
    """베이스 z축(수직) 기준으로 ang 만큼 돌린 방향 — 기울기(roll·pitch)는 그대로."""
    return qmul((0.0, 0.0, math.sin(ang / 2), math.cos(ang / 2)), q)


def set_q(o, q):
    o.x, o.y, o.z, o.w = q


def quat_angle_deg(a, b):
    dot = abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)
    return math.degrees(2.0 * math.acos(min(1.0, dot)))


class CartesianMove(Node):

    def __init__(self, side):
        super().__init__('cartesian_move')
        self.arm = Arm(side)
        self.helper = MoveGroupHelper(self, self.arm)
        self.helper.max_velocity_scaling = 0.1          # 판을 든 구간 — 천천히
        self.helper.max_acceleration_scaling = 0.1
        self.fk = self.create_client(GetPositionFK, '/compute_fk')

    def fk_pose(self, joints: dict):
        """{관절: 값} → 손끝(tcp) Pose (BASE_FRAME 기준)."""
        if not self.fk.wait_for_service(timeout_sec=5.0):
            raise SystemExit('/compute_fk 서비스가 없습니다 (moveit.launch.py 확인)')
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [self.arm.tcp_link]
        req.robot_state.joint_state.name = list(joints)
        req.robot_state.joint_state.position = [float(v) for v in joints.values()]
        future = self.fk.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        resp = future.result()
        if resp is None or resp.error_code.val != MoveItErrorCodes.SUCCESS or not resp.pose_stamped:
            raise SystemExit('FK 계산 실패')
        return resp.pose_stamped[0].pose

    def current_joints(self, names):
        spin_sleep(self, 0.3)
        js = self.helper.current_robot_state().joint_state
        d = dict(zip(js.name, js.position))
        return {j: d[j] for j in names}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', default='right', choices=['right', 'left'])
    ap.add_argument('--start', required=True, help='시작 저장 자세 (예: right_standby)')
    ap.add_argument('--goal', required=True, help='목표 저장 자세 (예: right_amr_above)')
    ap.add_argument('--lift', type=float, default=0.05, help='먼저 위로 들 높이 [m]')
    ap.add_argument('--file', default='~/openarm_poses.yaml')
    ap.add_argument('--yaw', choices=['goal', 'keep'], default='goal',
                    help='goal: 목표 자세의 수평 방향(yaw)까지 돌림 / keep: 시작 방향 그대로')
    ap.add_argument('--yaw-dir', choices=['short', '+', '-'], default='short',
                    help='yaw 회전 방향 (180° 근처면 + 또는 - 로 바깥쪽을 지정)')
    ap.add_argument('--yaw-steps', type=int, default=6, help='수평 이동 구간을 나눌 경유점 수')
    ap.add_argument('--min-frac', type=float, default=0.97,
                    help='이 비율 이상 계획되면 실행하고, 남은 끝 구간은 목표 자세로 관절 이동 (기본 0.97)')
    ap.add_argument('--speed', type=float, default=0.1, help='속도·가속도 scaling (0~1, 기본 0.1)')
    ap.add_argument('--plan-only', action='store_true', help='계획만 하고 실행하지 않음')
    ap.add_argument('--yes', action='store_true', help='확인 없이 바로 실행')
    args = ap.parse_args()

    start_j = load_pose(args.file, args.start, args.arm)
    goal_j = load_pose(args.file, args.goal, args.arm)

    rclpy.init()
    node = CartesianMove(args.arm)
    h = node.helper
    h.max_velocity_scaling = args.speed
    h.max_acceleration_scaling = args.speed
    if not (h.wait_for_servers(timeout_sec=30.0) and h.wait_for_joint_state(timeout_sec=10.0)):
        raise SystemExit('move_group 이나 joint_states 가 없습니다')

    # 1) 시작 자세로 (판이 비어 있는 구간이라 joint goal)
    node.get_logger().info(f"1) 시작 자세 '{args.start}' 로 이동 (joint goal)")
    if not h.go_to_joint_goal(start_j):
        raise SystemExit('시작 자세로 가지 못했습니다')

    # 2) 손끝 Pose — 둘 다 저장된 명령값(reference)으로 계산 (실제값은 중력으로 처진 값이라 섞으면 기울기가 어긋남)
    start_pose = node.fk_pose(start_j)
    goal_pose = node.fk_pose(goal_j)
    q0, qg = q_of(start_pose.orientation), q_of(goal_pose.orientation)
    dyaw = 0.0
    if args.yaw == 'goal':
        k = flat_axis(q0)
        d = heading(qg, k) - heading(q0, k)
        dyaw = math.atan2(math.sin(d), math.cos(d))
        print(f'   heading 기준 축: 손끝 {k}축 (수평에 가장 가까운 축)')
        if args.yaw_dir == '+' and dyaw < 0:
            dyaw += 2 * math.pi
        if args.yaw_dir == '-' and dyaw > 0:
            dyaw -= 2 * math.pi
    q_end = rotz(q0, dyaw)
    class _O: pass
    a_, b_ = _O(), _O(); set_q(a_, q_end); set_q(b_, qg)
    tilt = quat_angle_deg(a_, b_)
    print(f'   수직축 회전(yaw) {math.degrees(dyaw):+.1f}° 를 이동하며 돌리고, 기울기는 시작 자세 그대로 유지합니다')
    print(f'   목표 저장 자세와 도착 예정 방향 차이(기울기 차이): {tilt:.1f}°')
    if tilt > 10.0:
        print('   ※ 두 저장 자세 중 하나가 수평이 아닙니다. 도착 자세가 저장값과 꽤 달라질 수 있습니다.')
    if abs(abs(math.degrees(dyaw)) - 180) < 15 and args.yaw_dir == 'short':
        print('   ※ 회전이 180° 근처라 방향이 애매합니다. --yaw-dir + 또는 - 로 바깥쪽 방향을 정하세요.')

    # 3) 경유점 — 들기(회전 없음) → 수평 이동하며 yaw 를 나눠 회전 → 내리기
    lift = copy.deepcopy(start_pose); lift.position.z += args.lift
    goal = copy.deepcopy(goal_pose); set_q(goal.orientation, q_end)
    zh = max(goal.position.z, lift.position.z)
    waypoints = [lift]
    n = max(1, args.yaw_steps)
    for i in range(1, n + 1):
        f = i / n
        w = copy.deepcopy(lift)
        w.position.x = lift.position.x + (goal.position.x - lift.position.x) * f
        w.position.y = lift.position.y + (goal.position.y - lift.position.y) * f
        w.position.z = zh
        set_q(w.orientation, rotz(q0, dyaw * f))
        waypoints.append(w)
    waypoints.append(goal)
    orient = copy.deepcopy(goal.orientation)

    # 4) 직선 경로 계획
    traj, fraction = h.compute_cartesian_path(waypoints, max_step=0.01, avoid_collisions=True)
    if traj is None:
        raise SystemExit('Cartesian 경로 계획 실패')
    n = len(traj.joint_trajectory.points)
    dur = traj.joint_trajectory.points[-1].time_from_start if n else None
    print(f'   경로 점 {n}개, 소요 {dur.sec + dur.nanosec * 1e-9:.1f} s' if dur else '')
    print(f'   달성률 {fraction * 100:.2f}%  (기준 {args.min_frac * 100:.1f}%)')
    partial = fraction < 0.9999
    if fraction < args.min_frac:
        print('   직선으로 끝까지 못 갑니다 (관절 한계·충돌·특이점).')
        print('   --lift 값을 바꾸거나 목표 자세를 다시 잡으세요. 실행하지 않습니다.')
        return
    if partial:
        print(f'   경로의 {fraction * 100:.1f}% 까지 Cartesian 으로 가고, 남은 짧은 구간은 저장한 목표 자세로 관절 이동합니다')
    if args.plan_only:
        print('   --plan-only: 실행하지 않고 끝냅니다')
        return
    if not args.yes:
        input('   팔 주변을 확인하고 Enter 를 누르면 실행합니다 (Ctrl+C 로 취소) ')

    node.get_logger().info('2) Cartesian path 실행 (기울기 유지)')
    ok = h.execute_trajectory(traj)
    if ok and partial:
        node.get_logger().info('3) 남은 구간: 저장한 목표 자세로 joint goal')
        ok = h.go_to_joint_goal(goal_j)
    if ok:
        end = node.current_joints(list(goal_j))
        end_pose = node.fk_pose(end)
        print(f'   도착. 예정 방향과의 차이: {quat_angle_deg(orient, end_pose.orientation):.1f}°')
        print('   도착 관절값 vs 저장값[deg]: ' + '  '.join(
            f'J{i + 1}={math.degrees(end[j] - goal_j[j]):+.1f}' for i, j in enumerate(goal_j)))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
