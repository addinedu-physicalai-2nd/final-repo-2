#!/usr/bin/env python3
"""teleop 으로 만든 지금 자세(OpenArm 실제 관절값)를 이름 붙여 YAML 에 저장.

사용:  python3 save_pose.py <이름> [--arm right|left] [--file ~/openarm_poses.yaml]
예)    python3 save_pose.py right_receive
       python3 save_pose.py right_pour --arm right
저장되는 값은 mini 가 아니라 실제 팔 기준이라 mini 보정 오차와 무관하다.

[v2] 기본으로 컨트롤러 명령값(reference)을 저장한다.
  /joint_states(실제 위치)는 중력으로 처진 값이라, 그 값을 다시 명령하면 한 번 더 처진다.
  joint_trajectory_controller 가 떠 있으면(bringup 옵션 없음) 그 reference 를,
  없으면(forward 모드 · mini teleop) 실제 위치를 저장하고 경고를 띄운다.
  --source feedback 으로 예전처럼 실제 위치를 저장할 수도 있다.
"""
import argparse
import math
import os

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
try:
    from control_msgs.msg import JointTrajectoryControllerState
except ImportError:          # control_msgs 가 없으면 실제 위치만 쓴다
    JointTrajectoryControllerState = None

p = argparse.ArgumentParser()
p.add_argument('name')
p.add_argument('--arm', default='right', choices=['right', 'left'])
p.add_argument('--file', default='~/openarm_poses.yaml')
p.add_argument('--source', default='reference', choices=['reference', 'feedback'],
               help='reference: 컨트롤러 명령값(기본) / feedback: 실제 위치(/joint_states)')
args = p.parse_args()
path = os.path.expanduser(args.file)
joints = [f'openarm_{args.arm}_joint{i}' for i in range(1, 8)] + [f'openarm_{args.arm}_finger_joint1']

rclpy.init()
node = Node('save_pose')
got = {}
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
node.create_subscription(JointState, '/joint_states',
                         lambda m: got.update(dict(zip(m.name, m.position))) if all(j in m.name for j in joints) else None, qos)
ref = {}
if args.source == 'reference' and JointTrajectoryControllerState is not None:
    node.create_subscription(
        JointTrajectoryControllerState, f'/{args.arm}_joint_trajectory_controller/controller_state',
        lambda m: ref.update(dict(zip(m.joint_names, m.reference.positions))), 10)
for _ in range(30):                      # 최대 3초 대기
    rclpy.spin_once(node, timeout_sec=0.1)
    if got and (ref or args.source == 'feedback'):
        break
node.destroy_node()
rclpy.shutdown()
if not got:
    raise SystemExit('/joint_states 를 받지 못했습니다 (bringup, ROS_DOMAIN_ID 확인)')

poses = {}
if os.path.exists(path):
    poses = yaml.safe_load(open(path)) or {}
arm_joints = joints[:7]
if args.source == 'reference' and all(j in ref for j in arm_joints):
    src = 'reference (컨트롤러 명령값)'
    values = [ref[j] for j in arm_joints]
    diff = max(abs(ref[j] - got[j]) for j in arm_joints)
else:
    src = 'feedback (실제 위치)'
    values = [got[j] for j in arm_joints]
    diff = None
    if args.source == 'reference':
        print('경고: joint_trajectory_controller 명령값이 없어 실제 위치를 저장합니다 '
              '(forward 모드라면 MoveIt 으로 이동할 때 처진 만큼 어긋날 수 있음)')
poses[args.name] = {'arm': args.arm, 'joints': joints,
                    'positions': [round(float(v), 4) for v in values] + [round(float(got[joints[7]]), 4)],
                    'source': args.source if diff is not None or args.source == 'feedback' else 'feedback'}
yaml.safe_dump(poses, open(path, 'w'), sort_keys=False, allow_unicode=True)
print(f'{args.name} 저장 → {path}   [{src}]')
if diff is not None:
    print(f'  명령값과 실제 위치 차이 최대 {diff:.4f} rad ({math.degrees(diff):.2f}°)')
print('  ' + '  '.join(f'J{i+1}={v:+.3f}' for i, v in enumerate(poses[args.name]['positions'][:7]))
      + f"  grip={poses[args.name]['positions'][7]:.3f}")
