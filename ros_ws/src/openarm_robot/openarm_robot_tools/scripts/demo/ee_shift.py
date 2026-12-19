#!/usr/bin/env python3
"""왼팔 ACT 정책 명령을 중간에서 받아 손끝(TCP)을 베이스 축으로 조금 더 밀어 주는 보정 노드.

  정책 → (in-topic) → ee_shift → (out-topic) → safety_filter → 왼팔

  --mode grip (기본): 정책이 그리퍼를 닫기 시작하는 순간을 잡아서
      ① 그리퍼는 --ramp-s 동안 열린 채로 붙잡아 두고 ② 그동안 손끝을 (dx,dy,dz) 만큼 밀어 넣은 뒤 ③ 그리퍼 닫기를 풀어 줌.
      보정은 닫은 뒤 --hold-s 유지 → --fade-s 동안 0 으로 (빼내는 동작은 정책 그대로)
      잡기 높이 확인: 자세 파일에 left_grasp_<tool>(왼팔이 공구를 제대로 잡는 자리, pose_tuner 'sf left_grasp_hammer')가 있으면
      닫기 시도 때 손끝 높이가 그 자리 ±--z-tol-cm 안일 때만 밀어 넣음 (낮게/높게 잡으려는 시도는 무시 → 정책 그대로).
      밀어 넣는 중에 정책이 그리퍼를 다시 열면(재시도) 보정을 빨리 빼고 다음 닫기 시도를 다시 기다림.
  --mode x: 아래 설명처럼 손끝 x 위치에 따라 0 → 100%
  보정량 = (dx, dy, dz) × 진행률.  진행률 = 손끝 x 가 x_on → x_full 로 갈수록 0 → 1 (공구 쪽으로 깊이 들어갈수록 커짐)
  그래서 처음 접근할 땐 0, 마지막 잡는 순간 최대, 빼낼 때(x 가 줄면) 다시 줄어든다.

  x_on/x_full 을 안 주면 자세 파일의 left_pick_end_<tool> 손끝 x 기준: x_full = 그 x + 0.02, x_on = x_full - 0.08
  끝날 때(Ctrl+C) 이번 실행에서 손끝 x 최대값을 출력 → x_on/x_full 조정에 사용.

  관절 보정은 손끝 6D 야코비안(위치만 옮기고 방향은 그대로)의 감쇠 최소제곱, 관절당 최대 --max-deg(기본 6°).
  기구학은 /robot_state_publisher 의 robot_description(URDF) 에서 직접 계산 (MoveIt 서비스 안 씀, 지연 없음).

단독 실행 예 (policy_node 가 ee_dx_cm 설정 시 자동으로 띄움):
  python3 ee_shift.py --in-topic /ee_shift/in --out-topic /safety_filter/command --dx 1.5 --tool hammer
"""
import argparse
import math
import os
import signal
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import yaml
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from sensor_msgs.msg import JointState

p = argparse.ArgumentParser()
p.add_argument('--in-topic', required=True)
p.add_argument('--out-topic', required=True)
p.add_argument('--dx', type=float, default=0.0, help='cm')
p.add_argument('--dy', type=float, default=0.0)
p.add_argument('--dz', type=float, default=0.0)
p.add_argument('--x-on', type=float, default=None, help='m, 보정 시작 손끝 x')
p.add_argument('--x-full', type=float, default=None, help='m, 보정 최대 손끝 x')
p.add_argument('--tool', default='')
p.add_argument('--poses', default='~/openarm_poses.yaml')
p.add_argument('--max-deg', type=float, default=6.0)
p.add_argument('--mode', default='grip', choices=['grip', 'x'])
p.add_argument('--ramp-s', type=float, default=0.8, help='grip: 그리퍼 붙잡고 밀어 넣는 시간')
p.add_argument('--hold-s', type=float, default=1.5, help='grip: 닫은 뒤 보정 유지')
p.add_argument('--fade-s', type=float, default=1.5, help='grip: 보정 0 으로 줄이는 시간')
p.add_argument('--close-thresh', type=float, default=0.006, help='grip: 열린 값보다 이만큼 줄면 닫기 시작으로 봄')
p.add_argument('--z-tol-cm', type=float, default=1.0, help='grip: left_grasp_<tool> 높이와 이 이내일 때만 밀기')
p.add_argument('--x-tol-cm', type=float, default=5.0, help='grip: left_grasp_<tool> 보다 손끝 x 가 이만큼 이상 앞(작음)이면 무시')
p.add_argument('--grasp-pose', default='', help='기본 left_grasp_<tool>')
p.add_argument('--reopen', type=float, default=0.004, help='grip: 정책 명령이 열린 값-이 값 이상으로 돌아오면 재시도로 봄')
p.add_argument('--finger', default='openarm_left_finger_joint1')
p.add_argument('--base', default='openarm_body_link0')
p.add_argument('--tip', default='openarm_left_hand_tcp')
a, _ = p.parse_known_args()
JOINTS = [f'openarm_left_joint{i}' for i in range(1, 8)]


def rpy_mat(r, p_, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p_), math.sin(p_), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_mat(ax, t):
    ax = ax / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


class Chain:
    def __init__(self, urdf, base, tip):
        root = ET.fromstring(urdf)
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain, link = [], tip
        while link != base:
            j = by_child.get(link)
            if j is None:
                raise SystemExit(f'URDF 에서 {base} → {tip} 체인을 못 찾음')
            chain.append(j)
            link = j.find('parent').get('link')
        self.j = []
        for j in reversed(chain):
            o = j.find('origin')
            xyz = np.array([float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()])
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            ax = j.find('axis')
            axv = np.array([float(v) for v in ax.get('xyz').split()]) if ax is not None else np.array([0, 0, 1.0])
            self.j.append((j.get('name'), j.get('type'), xyz, rpy_mat(*rpy), axv))

    def fk(self, q):
        R, t = np.eye(3), np.zeros(3)
        for name, typ, xyz, Ro, ax in self.j:
            t = t + R @ xyz
            R = R @ Ro
            if typ in ('revolute', 'continuous'):
                R = R @ axis_mat(ax, q[name])
            elif typ == 'prismatic':
                t = t + R @ (ax * q[name])
        return R, t

    def jac(self, q, eps=1e-5):
        R0, t0 = self.fk(q)
        J = np.zeros((6, 7))
        for i, n in enumerate(JOINTS):
            q2 = dict(q)
            q2[n] += eps
            R1, t1 = self.fk(q2)
            J[:3, i] = (t1 - t0) / eps
            dR = R1 @ R0.T
            J[3:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2 * eps)
        return R0, t0, J


class Shift(Node):
    def __init__(self):
        super().__init__('ee_shift')
        cli = self.create_client(GetParameters, '/robot_state_publisher/get_parameters')
        if not cli.wait_for_service(timeout_sec=5.0):
            raise SystemExit('robot_state_publisher 없음')
        fut = cli.call_async(GetParameters.Request(names=['robot_description']))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        self.chain = Chain(fut.result().values[0].string_value, a.base, a.tip)
        self.d = np.array([a.dx, a.dy, a.dz]) / 100
        x_on, x_full = a.x_on, a.x_full
        if x_full is None and a.tool:
            pz = (yaml.safe_load(open(os.path.expanduser(a.poses))) or {}).get(f'left_pick_end_{a.tool}')
            if pz and pz.get('arm') == 'left':
                _, t = self.chain.fk(dict(zip(JOINTS, pz['positions'][:7])))
                x_full = float(t[0]) + 0.02
        if x_full is None:
            if a.mode == 'x':
                raise SystemExit('--x-full 또는 --tool(left_pick_end_<tool> 저장) 필요')
            x_full = 0.0
        self.ref = None
        gname = a.grasp_pose or (f'left_grasp_{a.tool}' if a.tool else '')
        if gname:
            gz = (yaml.safe_load(open(os.path.expanduser(a.poses))) or {}).get(gname)
            if gz and gz.get('arm') == 'left':
                _, t = self.chain.fk(dict(zip(JOINTS, gz['positions'][:7])))
                self.ref = t.copy()
                self.get_logger().info(f'잡기 기준 {gname}: 손끝 x {t[0]:.3f} z {t[2]:.3f} m '
                                       f'(높이 ±{a.z_tol_cm} cm 안의 닫기만 밀어 넣음)')
            elif gz:
                self.get_logger().warn(f'{gname} 가 arm: left 가 아님 → 높이 확인 안 함')
            else:
                self.get_logger().warn(f'{gname} 없음 → 높이 확인 안 함 (첫 닫기 시도에 밀어 넣음). '
                                       f'잡는 자리에서 pose_tuner "sf {gname}" 로 저장하면 높이 확인')
        self.fade_from, self.t_cancel, self.attempts = 0.0, None, []
        self.x_full = x_full
        self.x_on = x_on if x_on is not None else x_full - 0.08
        self.max = math.radians(a.max_deg)
        self.x_max, self.f_max, self.n = -9.0, 0.0, 0
        self.open_max, self.t_trig, self.hold_val = 0.0, None, None
        self.pub = self.create_publisher(JointState, a.out_topic, 10)
        self.create_subscription(JointState, a.in_topic, self.cb, 10)
        self.get_logger().info(f'ee_shift ({a.mode}): {a.in_topic} → {a.out_topic}, 보정 {np.round(self.d * 100, 2).tolist()} cm'
                               + (f', 손끝 x {self.x_on:.3f} → {self.x_full:.3f} m 에서 0 → 100%' if a.mode == 'x' else
                                  f', 그리퍼 닫기 시작 때 {a.ramp_s}s 동안 밀어 넣기'))

    def grip_factor(self, m, idx):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.hold_val = None
        if a.finger not in idx:
            self.no_finger = getattr(self, 'no_finger', 0) + 1
            if self.no_finger == 30:
                if self.x_full > 0:
                    a.mode = 'x'
                    self.get_logger().warn(f'정책 명령에 {a.finger} 가 없음 → x 모드로 전환 (손끝 x {self.x_on:.3f} → {self.x_full:.3f})')
                else:
                    self.get_logger().warn(f'정책 명령에 {a.finger} 가 없고 x 기준도 없음 → 보정 안 함')
            return 0.0
        g = m.position[idx[a.finger]]
        if self.t_cancel is not None:   # 재시도로 취소 → 0.3s 동안 빼기
            u = (now - self.t_cancel) / 0.3
            if u < 1.0:
                return self.fade_from * (1.0 - u)
            self.t_cancel = None
        if self.t_trig is None:
            self.open_max = max(self.open_max, g)
            closing = self.open_max > 0.02 and g < self.open_max - a.close_thresh
            if not closing:
                self.ignored = False
                return 0.0
            if getattr(self, 'ignored', False):
                return 0.0
            t = self.tcp
            why = ''
            if self.ref is not None:
                dz = (t[2] - self.ref[2]) * 100
                dxr = (t[0] - self.ref[0]) * 100
                if abs(dz) > a.z_tol_cm:
                    why = f'높이 {dz:+.1f} cm (허용 ±{a.z_tol_cm})'
                elif dxr < -a.x_tol_cm:
                    why = f'x {dxr:+.1f} cm (너무 앞)'
            self.attempts.append((round(float(t[0]), 3), round(float(t[2]), 3), why or '밀기'))
            if why:
                self.ignored = True
                self.get_logger().info(f'닫기 시도 #{len(self.attempts)} 무시: 손끝 x {t[0]:.3f} z {t[2]:.3f}, {why} → 정책 그대로')
                return 0.0
            self.t_trig = now
            self.get_logger().info(f'닫기 시도 #{len(self.attempts)} (명령 {g:.4f}, 손끝 x {t[0]:.3f} z {t[2]:.3f}) '
                                   f'→ 그리퍼 {a.ramp_s}s 붙잡고 손끝 밀어 넣기')
        dt = now - self.t_trig
        if dt < a.ramp_s + a.hold_s and g > self.open_max - a.reopen:   # 정책이 다시 엶 = 재시도
            u = min(1.0, dt / a.ramp_s)
            self.fade_from = u * u * (3 - 2 * u)
            self.t_trig, self.t_cancel, self.ignored = None, now, False
            self.get_logger().info(f'정책이 그리퍼를 다시 엶 → 보정 빼고 다음 닫기 시도 기다림')
            return self.fade_from
        if dt < a.ramp_s:
            self.hold_val = self.open_max
            u = dt / a.ramp_s
            return u * u * (3 - 2 * u)
        if dt < a.ramp_s + a.hold_s:
            return 1.0
        u = min(1.0, (dt - a.ramp_s - a.hold_s) / max(1e-3, a.fade_s))
        return 1.0 - u * u * (3 - 2 * u)

    def cb(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(j in idx for j in JOINTS) or not np.any(self.d):
            if self.n == 0:
                self.get_logger().warn(f'명령에 왼팔 관절이 없음 → 그대로 넘김 (이름 {list(m.name)[:3]}…)')
            self.n += 1
            self.pub.publish(m)
            return
        q = {j: m.position[idx[j]] for j in JOINTS}
        R, t, J = self.chain.jac(q)
        self.tcp = t
        if a.mode == 'x':
            f = min(1.0, max(0.0, (t[0] - self.x_on) / max(1e-3, self.x_full - self.x_on)))
        else:
            f = self.grip_factor(m, idx)
        self.x_max, self.f_max = max(self.x_max, float(t[0])), max(self.f_max, f)
        out = JointState(header=m.header, name=list(m.name), position=list(m.position),
                         velocity=list(m.velocity), effort=list(m.effort))
        if self.hold_val is not None and a.finger in idx:
            out.position[idx[a.finger]] = self.hold_val   # 밀어 넣는 동안 그리퍼 열린 채
        if f > 0:
            e = np.concatenate([self.d * f, np.zeros(3)])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            dq = np.clip(dq, -self.max, self.max)
            for k, j in enumerate(JOINTS):
                out.position[idx[j]] = float(m.position[idx[j]] + dq[k])
        self.pub.publish(out)
        self.n += 1
        if self.n % 30 == 0:
            self.get_logger().info(f'손끝 x {t[0]:.3f} m, 보정 {f * 100:.0f}%')


def main():
    rclpy.init()
    n = Shift()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'[ee_shift] 이번 실행 손끝 x 최대 {n.x_max:.3f} m, 보정 최대 {n.f_max * 100:.0f}% '
              f'(x_on {n.x_on:.3f}, x_full {n.x_full:.3f})', flush=True)
        if n.attempts:
            print('[ee_shift] 닫기 시도 (손끝 x, z, 처리): ' + ', '.join(f'{x:.3f}/{z:.3f} {w}' for x, z, w in n.attempts), flush=True)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
