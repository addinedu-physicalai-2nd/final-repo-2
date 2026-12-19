#!/usr/bin/env python3
"""저장한 자세를 관절값 숫자로 미세 조정하는 도구 (MoveIt joint goal, 교안 MoveGroupHelper 사용).

키보드 Servo 는 손끝을 축 방향으로 밀기 때문에 손목 각도를 1~2° 단위로 맞추기 어렵다.
여기서는 관절 하나를 원하는 만큼 바꾸고 그 자세로 이동한 뒤, 손끝 방향(roll/pitch/yaw)을 숫자로 확인한다.

실행 (bringup 옵션 없음 + moveit.launch.py 가 떠 있어야 함):
  python3 pose_tuner.py --arm right --pose right_receive
명령 (입력 후 Enter):
  6 +2        J6 를 +2° 바꾸고 이동        (각도 단위: deg)
  7 -0.5      J7 를 -0.5° 바꾸고 이동
  x +1        손끝을 베이스 x 방향으로 +1 cm 직선 이동 (Cartesian, 손끝 방향 그대로). y · z 도 같음 (단위: cm)
  p           현재 관절값 · 손끝 위치 · roll/pitch/yaw · 각 축의 수직선 대비 각도(기울기) 출력
  s <이름>    지금 목표(보낸 값) 자세를 저장 (이름 생략 시 불러온 이름에 덮어쓰기)
  sf <이름>   지금 실제 위치(엔코더 feedback)를 저장 — 처진 그대로의 실제 자리. 중력 보상 쓰는 데모용 자세는 이걸로
  l <이름>    저장 자세를 불러와 이동
  h           home(bringup 영점 자세)으로 이동
  q           끝내기
"""
import argparse
import math
import os

import rclpy
import tf2_ros
import yaml


def euler_from_quaternion(x, y, z, w):
    """쿼터니언 -> roll, pitch, yaw [rad] (ZYX, tf_transformations 와 같은 결과)."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.node import Node
from sensor_msgs.msg import JointState

from openarm_moveit.robot import BASE_FRAME, Arm
from openarm_moveit.utils import MoveGroupHelper, spin_sleep

MAX_STEP_DEG = 10.0      # 한 번에 바꿀 수 있는 최대 각도 (실수로 큰 값 입력 방지)
MAX_STEP_CM = 3.0        # x/y/z 한 번에 옮길 수 있는 최대 거리
MAX_IK_JUMP_DEG = 15.0   # IK 해가 지금 관절에서 이보다 많이 바뀌면 (다른 팔 구성으로 튐) 이동 안 함
CART_SPEED_CM_S = 1.0    # x/y/z 직선 이동 속도


def load_poses(path):
    if os.path.exists(path):
        with open(path) as f:
            return yaml.safe_load(f) or {}
    return {}


class PoseTuner(Node):

    def __init__(self, side, path):
        super().__init__('pose_tuner')
        self.arm = Arm(side)
        self.path = path
        self.helper = MoveGroupHelper(self, self.arm)
        self.helper.max_velocity_scaling = min(self.helper.max_velocity_scaling, 0.1)   # 천천히
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, None, spin_thread=True)
        self.joints = [f'openarm_{side}_joint{i}' for i in range(1, 8)]
        self.finger = f'openarm_{side}_finger_joint1'
        self.target = None          # {관절: 값}
        self.fk_cli = self.create_client(GetPositionFK, '/compute_fk')
        self.ik_cli = self.create_client(GetPositionIK, '/compute_ik')
        self.cart_cli = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.jtc = ActionClient(self, FollowJointTrajectory,
                                f'/{side}_joint_trajectory_controller/follow_joint_trajectory')
        self.name = None

    # --- 상태 -----------------------------------------------------------------
    def current_joints(self):
        spin_sleep(self, 0.2)       # 입력을 기다리는 동안 쌓인 joint_states 를 받아 최신 값으로
        js = self.helper.current_robot_state().joint_state
        d = dict(zip(js.name, js.position))
        return {j: d[j] for j in self.joints if j in d}, d.get(self.finger, 0.0)

    def print_state(self):
        cur, grip = self.current_joints()
        print('  관절[deg]: ' + '  '.join(f'J{i+1}={math.degrees(cur[j]):+7.2f}'
                                        for i, j in enumerate(self.joints) if j in cur))
        try:
            t = self.tf_buffer.lookup_transform(BASE_FRAME, self.arm.tcp_link, rclpy.time.Time())
            p, q = t.transform.translation, t.transform.rotation
            r, pi, y = euler_from_quaternion(q.x, q.y, q.z, q.w)
            print(f'  손끝 위치[m]: x={p.x:+.3f} y={p.y:+.3f} z={p.z:+.3f}')
            print(f'  손끝 방향[deg]: roll={math.degrees(r):+7.2f} pitch={math.degrees(pi):+7.2f} '
                  f'yaw={math.degrees(y):+7.2f}   (기준 {BASE_FRAME})')
            # 손끝 각 축이 수직선(베이스 z)과 이루는 각: 서빙판 법선 축이 0° 또는 180° 면 수평
            zx = 2 * (q.x * q.z - q.w * q.y)
            zy = 2 * (q.y * q.z + q.w * q.x)
            zz = 1 - 2 * (q.x * q.x + q.y * q.y)
            ang = {k: math.degrees(math.acos(max(-1.0, min(1.0, v)))) for k, v in (('x', zx), ('y', zy), ('z', zz))}
            tilt = {k: min(a, 180 - a) for k, a in ang.items()}
            k = min(tilt, key=tilt.get)
            print('  수직선과의 각[deg]: ' + '  '.join(f'{a}축={ang[a]:6.1f}' for a in 'xyz')
                  + f'   -> 가장 수직인 {k}축 기준 기울기 {tilt[k]:.1f}°')
        except tf2_ros.TransformException as e:
            print(f'  TF 를 읽지 못했습니다 — {e}')

    # --- 이동 -----------------------------------------------------------------
    def move(self, goal):
        if self.helper.go_to_joint_goal(goal):
            self.target = dict(goal)
            spin_sleep(self, 0.3)
            self.print_state()
            return True
        print('  이동 실패 — 목표를 되돌립니다')
        return False

    def load(self, name):
        pose = load_poses(self.path).get(name)
        if pose is None:
            print(f"  '{name}' 이 {self.path} 에 없습니다")
            return
        if pose.get('arm') != self.arm.side:
            print(f"  '{name}' 은 {pose.get('arm')} 팔 자세입니다 (지금 {self.arm.side})")
            return
        goal = {j: v for j, v in zip(pose['joints'], pose['positions']) if j in self.joints}
        print(f"  '{name}' 으로 이동")
        if self.move(goal):
            self.name = name

    def nudge(self, idx, deg):
        if not 1 <= idx <= 7:
            print('  관절 번호는 1~7')
            return
        if abs(deg) > MAX_STEP_DEG:
            print(f'  한 번에 {MAX_STEP_DEG}° 까지만 바꿀 수 있습니다')
            return
        if self.target is None:
            self.target, _ = self.current_joints()
        goal = dict(self.target)
        goal[self.joints[idx - 1]] += math.radians(deg)
        print(f'  J{idx} {deg:+.2f}° 이동')
        self.move(goal)

    def _call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=3.0):
            print(f'  {cli.srv_name} 서비스 없음 (moveit 확인)')
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        return fut.result()

    def shift(self, axis, cm):
        """손끝을 베이스(BASE_FRAME) 축 방향으로 cm 만큼. 방향(쿼터니언)은 그대로 두고 IK 로 관절 계산."""
        if abs(cm) > MAX_STEP_CM:
            print(f'  한 번에 {MAX_STEP_CM} cm 까지만 옮길 수 있습니다')
            return
        if self.target is None:
            self.target, _ = self.current_joints()
        js = JointState(name=list(self.target), position=[float(v) for v in self.target.values()])
        fk = GetPositionFK.Request()
        fk.header.frame_id = BASE_FRAME
        fk.fk_link_names = [self.arm.tcp_link]
        fk.robot_state.joint_state = js
        r = self._call(self.fk_cli, fk)
        if r is None or r.error_code.val != 1 or not r.pose_stamped:
            print('  FK 실패')
            return
        ps = r.pose_stamped[0]
        wp = ps.pose
        setattr(wp.position, axis, getattr(wp.position, axis) + cm / 100.0)
        cr = GetCartesianPath.Request()
        cr.header.frame_id = BASE_FRAME
        cr.group_name = self.arm.group
        cr.link_name = self.arm.tcp_link
        cr.start_state.joint_state = js          # 지금 목표(보낸 값)에서 시작 → 이어서 매끄럽게
        cr.waypoints = [wp]
        cr.max_step = 0.002
        cr.jump_threshold = 0.0
        cr.avoid_collisions = False
        r = self._call(self.cart_cli, cr)
        if r is None:
            return
        if r.fraction < 0.99:
            print(f'  직선 경로를 {r.fraction * 100:.0f}% 밖에 못 감 — 이동 안 함 (더 작게 시도)')
            return
        jt = r.solution.joint_trajectory
        idx = [jt.joint_names.index(j) for j in self.joints]
        pts = [[p.positions[i] for i in idx] for p in jt.points]
        last = pts[-1]
        jump = math.degrees(max(abs(last[k] - self.target[j]) for k, j in enumerate(self.joints)))
        if jump > MAX_IK_JUMP_DEG:
            print(f'  관절이 {jump:.1f}° 까지 바뀜 — 이동 안 함. 더 작게 시도')
            return
        # 시간 다시 매기기: 일정 속도 + 시작/끝 부드럽게 (smoothstep)
        T = max(1.5, abs(cm) / CART_SPEED_CM_S)
        out = JointTrajectory(joint_names=list(self.joints))
        n = len(pts)
        for k, q in enumerate(pts[1:], start=1):
            u = k / (n - 1)
            # smoothstep 의 역: 시간 t 에서 진행률이 smoothstep(t/T) 가 되도록 → 점 k 를 시간 T*inv(u) 에
            lo, hi = 0.0, 1.0
            for _ in range(30):
                mid = (lo + hi) / 2
                if mid * mid * (3 - 2 * mid) < u:
                    lo = mid
                else:
                    hi = mid
            t = T * (lo + hi) / 2
            out.points.append(JointTrajectoryPoint(positions=[float(v) for v in q],
                                                   time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        if not self.jtc.wait_for_server(timeout_sec=3.0):
            print(f'  {self.arm.side} JTC 없음 (oa_mode.sh {self.arm.side} jtc)')
            return
        g = FollowJointTrajectory.Goal()
        g.trajectory = out
        print(f'  손끝 {axis} {cm:+.1f} cm 직선 (Cartesian, 방향 유지), {len(out.points)} 점, {T:.1f}s')
        fut = self.jtc.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print('  JTC 가 거부')
            return
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=T + 10.0)
        self.target = {j: float(last[k]) for k, j in enumerate(self.joints)}
        spin_sleep(self, 0.3)
        self.print_state()

    def save(self, name, feedback=False):
        name = name or self.name
        if not name:
            print('  저장할 이름을 주세요: s <이름>')
            return
        if self.target is None:
            self.target, _ = self.current_joints()
        cur, grip = self.current_joints()
        src = cur if feedback else self.target
        if feedback:
            d = max(abs(cur[j] - self.target[j]) for j in self.joints)
            print(f'  실제 위치로 저장 (보낸 값과 최대 {math.degrees(d):.2f}° 차이 = 처짐)')
        poses = load_poses(self.path)
        poses[name] = {'arm': self.arm.side, 'joints': self.joints + [self.finger],
                       'positions': [round(float(src[j]), 4) for j in self.joints] + [round(float(grip), 4)],
                       'source': 'feedback' if feedback else 'reference'}
        with open(self.path, 'w') as f:
            yaml.safe_dump(poses, f, sort_keys=False, allow_unicode=True)
        self.name = name
        print(f"  '{name}' 저장 → {self.path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', default='right', choices=['right', 'left'])
    ap.add_argument('--pose', default='', help='시작할 저장 자세 이름')
    ap.add_argument('--file', default='~/openarm_poses.yaml')
    args = ap.parse_args()

    # 같은 폴더에 oa_mode.sh 가 있으면 이 팔을 JTC 로 자동 전환 (pose_tuner 는 JTC 필요)
    mode_sh = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'oa_mode.sh')
    if os.path.exists(mode_sh):
        import subprocess
        subprocess.run(['bash', mode_sh, args.arm, 'jtc'])

    rclpy.init()
    node = PoseTuner(args.arm, os.path.expanduser(args.file))
    h = node.helper
    if not (h.wait_for_servers(timeout_sec=30.0) and h.wait_for_joint_state(timeout_sec=10.0)):
        raise SystemExit('move_group 이나 joint_states 가 없습니다 (bringup 옵션 없이 + moveit.launch.py)')
    if args.pose:
        node.load(args.pose)
    else:
        node.print_state()
    print(__doc__.split('명령 (입력 후 Enter):')[1])
    try:
        while rclpy.ok():
            line = input(f"[{node.name or '-'}] > ").strip()
            if not line:
                continue
            cmd, *rest = line.split()
            if cmd == 'q':
                break
            elif cmd == 'p':
                node.print_state()
            elif cmd == 's':
                node.save(rest[0] if rest else None)
            elif cmd == 'sf':
                node.save(rest[0] if rest else None, feedback=True)
            elif cmd == 'l' and rest:
                node.load(rest[0])
            elif cmd == 'h':
                h.go_to_named('home')
                node.target = None
            elif cmd in ('x', 'y', 'z') and rest:
                try:
                    node.shift(cmd, float(rest[0]))
                except ValueError:
                    print('  예: x +1  (손끝을 x 로 +1 cm)')
            elif cmd.isdigit() and rest:
                try:
                    node.nudge(int(cmd), float(rest[0]))
                except ValueError:
                    print('  예: 6 +2  (J6 를 +2°)')
            else:
                print('  알 수 없는 명령')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

