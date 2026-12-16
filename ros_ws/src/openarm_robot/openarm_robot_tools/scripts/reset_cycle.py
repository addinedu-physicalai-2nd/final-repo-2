#!/usr/bin/env python3
"""ACT 추론 테스트 사이의 리셋을 Enter 로 한 단계씩 진행.

  [Enter] 1) 그리퍼 천천히 열기 (--open, 기본 0.02)
          2) 사람이 도구를 빼서 페그보드에 다시 건다
  [Enter] 3) 왼팔을 저장 자세(--pose, 기본 left_start)로 천천히 복귀 (팔 7관절만)
  [Enter] 4) (선택) 그리퍼를 시작 값(--start-grip)으로
  -> 다시 policy 실행

사용:
  python3 reset_cycle.py
  python3 reset_cycle.py --open 0.02 --vel 0.2 --start-grip 0.02
  python3 reset_cycle.py --loop          # 끝나면 다시 1)부터 (Ctrl+C 로 종료)

전제: forward 모드 bringup, policy 노드는 멈춘 상태(q+Enter).
      왼팔이 forward 면 forward 로, pick_and_handover 뒤라 joint_trajectory 가 켜져 있으면
      JTC 로 복귀한 다음 forward 로 되돌린다(--stay-jtc 면 그대로 둠).
"""
import argparse, os, sys, time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from control_msgs.action import GripperCommand, FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController

FWD = 'left_forward_position_controller'
JTC = 'left_joint_trajectory_controller'


def dur(t):
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


class Reset(Node):
    def __init__(self, a):
        super().__init__('reset_cycle')
        self.a = a
        self.arm = 'left'
        self.state = {}
        self.create_subscription(JointState, '/joint_states', self._cb, 10)
        self.pub = self.create_publisher(
            Float64MultiArray, f'/{self.arm}_forward_position_controller/commands', 10)
        self.grip = ActionClient(self, GripperCommand, f'/{self.arm}_gripper_controller/gripper_cmd')
        self.jtc = ActionClient(self, FollowJointTrajectory, f'/{JTC}/follow_joint_trajectory')
        self.c_list = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.c_sw = self.create_client(SwitchController, '/controller_manager/switch_controller')

    def _call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=3.0):
            return None
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
        return f.result()

    def controllers(self):
        r = self._call(self.c_list, ListControllers.Request())
        return {} if r is None else {c.name: c.state for c in r.controller}

    def switch(self, on, off):
        req = SwitchController.Request()
        req.activate_controllers = [on]
        req.deactivate_controllers = [off] if self.controllers().get(off) == 'active' else []
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True
        req.timeout = dur(5.0)
        r = self._call(self.c_sw, req)
        ok = r is not None and r.ok and self.controllers().get(on) == 'active'
        print(f'  컨트롤러 전환 {off} -> {on}: {"성공" if ok else "실패"}')
        return ok

    def _cb(self, m):
        for n, q in zip(m.name, m.position):
            self.state[n] = q

    def spin_for(self, t):
        end = time.time() + t
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def arm_names(self):
        return [f'openarm_{self.arm}_joint{k}' for k in range(1, 8)]

    def finger(self):
        return self.state.get(f'openarm_{self.arm}_finger_joint1')

    # ---------- gripper ----------
    def gripper_to(self, target, steps=None):
        if not self.grip.wait_for_server(timeout_sec=3.0):
            print('  [ERR] 그리퍼 액션 서버 없음 (ros2 action list | grep gripper)')
            return
        self.spin_for(0.2)
        cur = self.finger()
        cur = target if cur is None else cur
        steps = steps or max(1, int(abs(target - cur) / 0.003))   # 0.003 씩
        for p in np.linspace(cur, target, steps + 1)[1:]:
            g = GripperCommand.Goal()
            g.command.position = float(p)
            g.command.max_effort = self.a.effort
            self.grip.send_goal_async(g)
            self.spin_for(self.a.grip_dt)
        self.spin_for(0.3)
        print(f'  그리퍼 {cur:.3f} -> {target:.3f} (현재 {self.finger():.3f})')

    def _arm_to_jtc(self, jn, cur, diff, T):
        if not self.jtc.wait_for_server(timeout_sec=3.0):
            print('  [ERR] JTC 액션 서버 없음'); return False
        jt = JointTrajectory(joint_names=jn)
        for t in np.arange(0.05, T + 1e-9, 0.05):
            s = t / T; s = 3 * s**2 - 2 * s**3
            jt.points.append(JointTrajectoryPoint(positions=(cur + diff * s).tolist(),
                                                  time_from_start=dur(float(t))))
        f = self.jtc.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt))
        rclpy.spin_until_future_complete(self, f)
        h = f.result()
        if h is None or not h.accepted:
            print('  [ERR] 궤적 거부됨'); return False
        r = h.get_result_async()
        rclpy.spin_until_future_complete(self, r, timeout_sec=T + 10)
        self.spin_for(0.3)
        err = np.degrees(np.max(np.abs(cur + diff - np.array([self.state[n] for n in jn]))))
        print(f'  복귀 완료, 오차 최대 {err:.2f}°')
        return True

    # ---------- arm ----------
    def arm_to(self, goal):
        self.spin_for(0.3)
        jn = self.arm_names()
        if any(n not in self.state for n in jn):
            print('  [ERR] /joint_states 에 왼팔 관절이 없음'); return False
        cur = np.array([self.state[n] for n in jn])
        diff = goal - cur
        T = max(np.max(np.abs(diff)) / self.a.vel, 0.5)
        print(f'  최대 변화 {np.degrees(np.max(np.abs(diff))):.1f}° -> {T:.1f}s')
        st = self.controllers()
        if st.get(JTC) == 'active':                       # pick_and_handover 뒤: trajectory 로 복귀
            print('  (joint_trajectory_controller 로 이동)')
            ok = self._arm_to_jtc(jn, cur, diff, T)
            if ok and self.a.to_forward:
                self.switch(FWD, JTC)
                print('  ※ 다음 policy 전에 safety_filter 를 재시작하세요')
            return ok
        if st.get(FWD) != 'active':
            print(f'  [ERR] {FWD}, {JTC} 둘 다 active 아님 -> ros2 control list_controllers 확인'); return False
        steps = int(T / 0.02)
        for i in range(1, steps + 1):
            s = i / steps
            s = 3 * s**2 - 2 * s**3
            self.pub.publish(Float64MultiArray(data=(cur + diff * s).tolist()))
            self.spin_for(0.02)
        for _ in range(10):
            self.pub.publish(Float64MultiArray(data=goal.tolist()))
            self.spin_for(0.02)
        self.spin_for(0.3)
        err = np.degrees(np.max(np.abs(goal - np.array([self.state[n] for n in jn]))))
        print(f'  복귀 완료, 오차 최대 {err:.2f}°')
        if err > 5:
            print('  [WARN] 안 움직였거나 크게 어긋남 -> '
                  'ros2 control list_controllers 로 left_forward_position_controller active 확인')
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pose', default='left_start')
    ap.add_argument('--file', default=os.path.expanduser('~/openarm_poses.yaml'))
    ap.add_argument('--open', type=float, default=0.02, help='놓을 때 그리퍼 값')
    ap.add_argument('--start-grip', type=float, default=None, help='복귀 후 그리퍼 값 (생략하면 그대로)')
    ap.add_argument('--vel', type=float, default=0.2, help='팔 최대 관절 속도 rad/s')
    ap.add_argument('--grip-dt', type=float, default=0.15, help='그리퍼 단계 사이 시간(s), 크면 더 천천히')
    ap.add_argument('--effort', type=float, default=10.0)
    ap.add_argument('--loop', action='store_true')
    ap.add_argument('--stay-jtc', dest='to_forward', action='store_false',
                    help='JTC 로 복귀한 뒤 forward 로 되돌리지 않음')
    a = ap.parse_args()

    p = yaml.safe_load(open(a.file)).get(a.pose)
    if p is None or p['arm'] != 'left':
        sys.exit(f'[ERR] {a.file} 에 왼팔 자세 {a.pose} 가 없음')
    goal = np.array(p['positions'][:7], dtype=float)

    rclpy.init()
    node = Reset(a)
    node.spin_for(0.5)
    try:
        while True:
            input('\n[1/3] Enter = 그리퍼 열기 (도구를 받칠 준비)')
            node.gripper_to(a.open)
            input('[2/3] 도구를 빼서 페그보드에 건 뒤, 팔 주변이 비었으면 Enter = 시작 자세로 복귀')
            node.arm_to(goal)
            if a.start_grip is not None:
                input('[3/3] Enter = 그리퍼를 시작 값으로')
                node.gripper_to(a.start_grip)
            print('-> 리셋 끝. policy 를 다시 실행하세요.')
            if not a.loop:
                break
    except KeyboardInterrupt:
        print('\n중단')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
