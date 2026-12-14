"""팔 노드 (ros2_control 버전): 예전 arm_server(LeRobot, 소켓) + arm_bridge 를 ROS 안에서 한 노드로.

밑에서는 ros2_control 표준만 씀 (docs/ENGINEERING_LOG.md D23·D24):
  (팔 ros2_control 은 이름공간 /omx: mobile_robot_arm/topics.py)
  보냄  /omx/arm_controller/follow_joint_trajectory (관절 5개), /omx/gripper_controller/follow_joint_trajectory (그리퍼)
        → 둘을 같은 시각표로 같이 보냄. 따로 두는 이유: 컨트롤러가 멈춤·취소 때 '잰 자세'를 붙잡는데 그리퍼가 같이 있으면
          공구에 막힌 위치를 붙잡아 쥐는 힘이 0 → 팔을 멈춰도 그리퍼는 계속 꽉 (D24 검토)
        /omx/dynamixel_hardware_interface/set_dxl_torque (힘 켜기·끄기: 켤 땐 목표 = 지금 자세 먼저, 끌 땐 home 에서만)
  읽음  /omx/joint_states, /omx/dynamic_joint_states (arm_sense.JointReader), /omx/dynamixel_hardware_interface/dxl_state (힘 상태)
위로는 예전과 같은 이름을 그대로 냄 (다른 모듈이 안 깨지게, INTERFACES.md 2-6):
  /arm/state (String, 10Hz)  idle / moving_support / supporting / moving_done / moving_run / holding / stopped / error / offline
  /arm/support, /arm/done, /arm/stop, /arm/home (Trigger)
  /arm/run (mobile_robot_interfaces/ArmRun 액션)  ← 임무 노드 (예전 소켓 'run')
  /arm/lend (SetBool) + /arm/lend_alive (Bool)    ← 모방학습 정책 노드가 팔을 잠깐 빌림 (D40): 빌려 간 동안 state=moving_policy,
        다른 명령은 모두 거절. 정책 노드가 2초 넘게 소식이 없으면 stopped (팔은 컨트롤러의 마지막 목표에서 힘 유지)
동작 규칙은 arm_server 그대로 (arm_core): 쥐기/열기 점에서 멈추고 1초, 스르르 열기, 경계 거부, 찍어 둔 범위 밖 자세 거부,
부딪힘(컨트롤러의 경로 오차 한계)이면 그 자리에 멈춤(힘 유지), home 이면 힘 OFF.
"""
import json
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from mobile_robot_arm import arm_core as core
from mobile_robot_arm import topics
from mobile_robot_arm.arm_bridge import SAY, arm_event
from mobile_robot_arm.arm_sense import JointReader

OFFLINE_SEC = 1.0
LEND_TIMEOUT = 2.0               # 정책 노드가 /arm/lend_alive 를 이만큼 안 보내면 빌려준 것을 거둠 (D40)
CODE_OK, CODE_PATH = 0, -4       # FollowJointTrajectory.Result error_code (도착 허용은 컨트롤러가 안 봄 → -5 없음)


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        p = self.declare_parameter
        self.seq_name = p('seq', 'cycle').value
        self.support_end = int(p('support_end', 6).value)
        self.speed = float(p('speed', 1.5).value)
        self.release_at_home = bool(p('release_at_home', True).value)
        ctrl = p('controller', topics.ARM_FJT).value
        gctrl = p('gripper_controller', topics.GRIPPER_FJT).value

        cb = ReentrantCallbackGroup()
        self.reader = JointReader(self)
        self.torque = None                                # 전부 힘 ON 인가 (None = 아직 모름. 12-14: 없으면 on_connect 가 dxl_state 전에 죽었음)
        self.torque_any = None                            # 하나라도 힘 ON 인가 (끄기 확인용)
        from dynamixel_interfaces.msg import DynamixelState
        self.create_subscription(DynamixelState, topics.DXL_STATE, self.on_dxl, 10)
        from control_msgs.action import FollowJointTrajectory
        self.FJT = FollowJointTrajectory
        self.jtc = ActionClient(self, FollowJointTrajectory, ctrl, callback_group=cb)
        self.jtc_g = ActionClient(self, FollowJointTrajectory, gctrl, callback_group=cb)
        self.cli_torque = self.create_client(SetBool, topics.TORQUE_SRV, callback_group=cb)

        self.pub_state = self.create_publisher(String, '/arm/state', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        for name in ('support', 'done', 'stop', 'home'):
            self.create_service(Trigger, f'/arm/{name}', self._srv(name), callback_group=cb)
        from mobile_robot_interfaces.action import ArmRun
        self.ArmRun = ArmRun
        ActionServer(self, ArmRun, '/arm/run', execute_callback=self.on_run, goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=self.on_run_cancel, callback_group=cb)
        from std_msgs.msg import Bool
        self.create_service(SetBool, '/arm/lend', self.on_lend, callback_group=cb)
        self.create_subscription(Bool, '/arm/lend_alive', self.on_lend_alive, 10, callback_group=cb)
        self.lend_t = 0.0

        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.state, self.msg, self.last_pub = 'offline', '', None
        self.resume = None                                 # 처음 연결 / 다시 연결 때 정할 상태
        self.grip_cmd = None                               # 마지막으로 보낸 그리퍼 목표 (≤ 10.5 = 꽉 쥐는 중)
        self.hold_q = None
        self.kind = 'tray'
        self.worker = None
        self.goal = None                                   # 지금 컨트롤러에 보낸 목표 (멈출 때 취소)
        self.off_since, self.off_told = None, False
        self.connecting = False
        self.create_timer(0.1, self.tick, callback_group=cb)
        self.get_logger().info(f'arm_node 시작 (ros2_control, 경로 "{self.seq_name}" 받쳐줘 1~{self.support_end}번, 속도 x{self.speed})')

    # ---------- 상태 ----------
    def set(self, state, msg=''):
        if state != self.state or msg:
            self.get_logger().info(f'팔 상태: {self.state} → {state} {msg}'.rstrip())
        self.state, self.msg = state, msg

    def alert(self, text, level='warn'):
        """안전에 관한 줄(경고·오류): robot 화면엔 event_console 이 /rosout 경고 이상을 띄움 (노드 출력은 own_log).
        평소 상태 변화(info)는 로그 파일에만 (화면 정리, 12-07)."""
        (self.get_logger().error if level == 'error' else self.get_logger().warn)(text)

    def event(self, icon, text):
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': 'arm'}, ensure_ascii=False)))

    def on_dxl(self, m):
        # 패치한 드라이버가 내는 값 = 드라이버가 마지막으로 쓴 힘 상태 (모터가 과부하로 스스로 끈 건 hw_state 오류로 보임)
        self.torque = bool(m.torque_state) and all(m.torque_state)          # 전부 켜짐
        self.torque_any = bool(m.torque_state) and any(m.torque_state)      # 하나라도 켜짐 (끄기 확인은 이걸로)

    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def tick(self):
        if self.state == 'moving_policy' and time.time() - self.lend_t > LEND_TIMEOUT:
            with self.lock:                                   # 그사이 정상으로 돌려받았을 수 있음 → 잠근 뒤 다시 확인
                if self.state == 'moving_policy' and time.time() - self.lend_t > LEND_TIMEOUT:
                    self.alert('정책 노드 소식 없음 → 팔은 그 자리에서 힘 유지 (stopped)', 'error')
                    self.finish_lend('stopped', '정책 노드 소식 없음')
        fresh = self.reader.fresh()
        # 정책이 팔을 쓰는 중엔 offline 으로 바꾸지 않음 (다시 연결 처리가 그리퍼 명령을 보내 정책과 겹침). 끊기면 정책 노드가 멈추고 돌려줌
        if not fresh and not self.busy() and self.state not in ('offline', 'moving_policy'):
            self.resume = 'idle' if self.state == 'idle' else 'stopped'
            self.set('offline', '팔 상태가 안 옴 (arm_control 켜졌나, USB·12V)')
        if fresh and self.state == 'offline' and not self.connecting:   # 힘 끄기가 몇 초 걸려도 한 번만 (타이머가 다시 들어오지 않게)
            self.connecting = True
            threading.Thread(target=self.on_connect, daemon=True).start()
        self.pub_state.publish(String(data=self.state))
        if self.state == 'offline':
            self.off_since = self.off_since or time.time()
            if time.time() - self.off_since > 5.0 and not self.off_told:
                self.event('⚠️', '팔 연결 안 됨 (arm_control·USB·12V 확인)')
                self.off_told = True
        else:
            self.off_since, self.off_told = None, False
        if self.state != self.last_pub:
            ev = arm_event(self.last_pub, self.state)
            if ev:
                self.event(*ev)
            self.last_pub = self.state

    def on_connect(self):
        """처음 (또는 다시) 팔 값이 들어옴 (arm_server.connect 와 같음): home 이면 힘 OFF → idle.
        아니면 그 자리에서 힘 유지. 그리퍼가 공구에 막혀 덜 닫혀 있으면 쥔 것으로 → 꽉 쥐고 holding, 빈손이면 stopped."""
        try:
            if not self.busy():
                self.stop_evt.clear()                       # 예전 멈춤이 남아 있으면 아래 '꽉 쥐기'가 바로 취소됨 (검증 1)
            t_end = time.time() + 2.0                      # 힘 상태(dxl_state)를 알 때까지 잠깐 기다림
            while self.torque is None and time.time() < t_end:
                time.sleep(0.05)
            d = core.load()
            q = self.reader.pose()
            if q is None:
                return
            if self.resume in (None, 'idle') and core.at_home(q, d):
                if self.release_at_home and self.torque_any and not self.holding_tool(q):   # 쥔 공구는 떨어뜨리지 않음
                    self.torque_set(False)
                self.set('idle', '팔 연결됨')
            else:
                held = q['gripper'] < core.GRIP_OPEN - 4
                if held:
                    # 쥔 것으로 본다 (보내기가 실패해도): 그래야 '제자리로'가 그리퍼를 여는 빈손 길이 아니라 pick 거꾸로(칸에 넣기)로 감
                    self.grip_cmd = core.GRIP_FIRM
                    self.hold_q = dict(q, gripper=core.GRIP_FIRM)
                    if self.torque:
                        self.send_traj([(dict(q, gripper=core.GRIP_FIRM), 0.05)], gripper_only=True)
                self.set('holding' if held else 'stopped', '켤 때 home 이 아님 → 힘 유지. "핑키야, 제자리로 가"')
            self.resume = None
        finally:
            self.connecting = False

    # ---------- 힘 ----------
    def holding_tool(self, q):
        """공구를 쥐었나: 그리퍼가 덜 열렸거나 마지막 명령이 '꽉'. home 이어도 쥐었으면 힘을 빼지 않음 (공구가 떨어짐)."""
        closed = q is not None and q.get('gripper', core.GRIP_OPEN) < core.GRIP_OPEN - 4
        return closed or (self.grip_cmd is not None and self.grip_cmd <= core.GRIP_FIRM + 0.5)

    def torque_set(self, on, timeout=3.0):
        if not self.cli_torque.wait_for_service(timeout_sec=1.0):
            self.alert('set_dxl_torque 서비스 없음', 'error')
            return False

        def done():
            return self.torque is True if on else self.torque_any is False

        def ask(v):
            fut = self.cli_torque.call_async(SetBool.Request(data=v))
            t = time.time() + 1.0
            while not fut.done() and time.time() < t:
                time.sleep(0.02)
            return fut.result() if fut.done() else None

        t_end = time.time() + timeout
        r = ask(on)
        if not on and r is not None and r.message.startswith('Already') and self.torque_any:
            # 드라이버는 '하나라도 꺼짐'이면 '이미 꺼짐'으로 답하고 아무것도 안 함 → 켰다가 다시 끔 (home 에서만 불림)
            ask(True)
            time.sleep(0.2)
            ask(False)
        while time.time() < t_end and not done():                  # 'Already…' 답은 안 믿고 dxl_state 로 확인
            time.sleep(0.02)
        ok = done()
        self.get_logger().info(f'팔 힘 {"ON" if on else "OFF"}: {"확인" if ok else "확인 못 함"}')
        if not ok:
            self.alert(f'팔 힘 {"ON" if on else "OFF"} 확인 못 함', 'error')
        return ok

    def ensure_torque(self):
        """움직이기 전 힘 켜기. 켜기 전에 컨트롤러 목표를 지금 자세로 (손으로 옮긴 뒤 켜도 예전 목표로 튀지 않게)."""
        if self.torque:
            return True
        q = self.reader.pose()
        if q is None:
            return False
        ok, why = self.send_traj([(q, 0.2)], hold_only=True)
        if not ok:                                   # 목표를 못 맞췄으면 힘을 켜지 않음 (켜는 순간 예전 목표로 튐)
            self.alert(f'힘 켜기 전 목표 맞추기 실패: {why}', 'error')
            return False
        return self.torque_set(True)

    # ---------- 컨트롤러에 보내기 ----------
    def _goal(self, names, pts, index=None):
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        goal = self.FJT.Goal()
        goal.trajectory.joint_names = names
        for q, t in pts:
            r = core.to_rad(q)
            pos = r[:5] if index is None else [r[index]]
            pt = JointTrajectoryPoint(positions=pos, velocities=[0.0] * len(pos))
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            goal.trajectory.points.append(pt)
        return goal

    def _send(self, client, goal):
        if not client.wait_for_server(timeout_sec=2.0):
            return None
        fut = client.send_goal_async(goal)
        t_end = time.time() + 3.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.01)
        gh = fut.result() if fut.done() else None
        return gh if gh is not None and gh.accepted else None

    def send_traj(self, seg, gripper_only=False, hold_only=False):
        """seg = [(LeRobot 자세 dict, 도착 s)]. 팔(관절 5개)과 그리퍼를 같은 시각표로 두 컨트롤러에. (성공?, 이유).
        멈춤이면 팔 목표만 취소 → 팔은 그 자리에 서고 그리퍼는 계속 쥠. 시간 넘김·팔 값 끊김이면 실패 (멈춰 있음)."""
        pts = list(seg)
        if hold_only and self.grip_cmd is not None and self.grip_cmd <= core.GRIP_FIRM + 0.5:
            pts = [(dict(q, gripper=self.grip_cmd), t) for q, t in pts]   # 공구를 쥐고 있으면 그리퍼는 잰 위치 말고 계속 꽉 (검증 2)
        if not gripper_only and not hold_only and core.firm(pts[0][0]):
            cur = self.reader.pose()                        # 꽉 쥐는 구간: 출발 순간부터 그리퍼 = 꽉 (보간하면 힘이 빠짐)
            if cur is not None:
                pts = [(dict(cur, gripper=pts[0][0]['gripper']), 0.0)] + pts
                pts = [(q, t + 0.05) for q, t in pts]
        gh_g = self._send(self.jtc_g, self._goal(['gripper_joint_1'], pts, index=5))   # 힘 켜기 전 맞추기도 그리퍼까지
        if gh_g is None:
            return False, 'gripper_controller 가 목표를 받지 않음 (arm_control motion:=true)'
        if gripper_only:
            gh, res = gh_g, gh_g.get_result_async()
        else:
            gh = self._send(self.jtc, self._goal(core.NAMES[:5], pts))
            self.arm_gh = gh
            if gh is None:
                return False, 'arm_controller 가 목표를 받지 않음 (arm_control motion:=true)'
            res = gh.get_result_async()
        self.goal = gh
        t_limit = time.time() + pts[-1][1] + 5.0
        stale_since = None
        try:
            while not res.done():
                why = ''
                if self.stop_evt.is_set():
                    why = 'stop'
                elif time.time() > t_limit:
                    why = '움직임이 시간 안에 안 끝남'
                elif not self.reader.fresh():
                    stale_since = stale_since or time.time()
                    if time.time() - stale_since > 1.0:
                        why = '움직이는 중 팔 상태가 끊김'
                else:
                    stale_since = None
                if why:
                    if not gripper_only:
                        gh.cancel_goal_async()                # 팔만 세움 (그리퍼 목표는 그대로 → 계속 쥠)
                    t_end = time.time() + 2.0
                    while not res.done() and time.time() < t_end:
                        time.sleep(0.01)
                    return False, '' if why == 'stop' else why
                time.sleep(0.01)
        finally:
            self.goal = None
        r = res.result().result
        if r.error_code == CODE_OK:
            return True, ''
        if r.error_code == CODE_PATH:
            return False, '움직이다 무언가에 걸려 멈췄어요'
        return False, f'컨트롤러 오류 {r.error_code} {r.error_string}'

    def settle(self, target, tol=1.0, timeout=1.5):
        """쥐기·열기 전에 팔이 정말 그 자리에 왔나 (arm_server settle: 1 단위 안, 최대 1.5 s)."""
        t_end = time.time() + timeout
        while time.time() < t_end and not self.stop_evt.is_set():
            q = self.reader.pose()
            if q is not None and core.dist(q, target) < tol:
                return
            time.sleep(0.02)

    # ---------- 실행 ----------
    def run_path(self, path, moving, after):
        """경로를 끝까지. 끝난 상태와 이유를 돌려줌. 어디서 멈춰도 힘은 유지. (stop_evt 는 begin 에서 지움)"""
        self.set(moving)
        cur = self.reader.pose()
        if cur is None:
            self.set('error', '팔 상태가 안 옴')
            return self.state, self.msg
        if not self.ensure_torque():
            self.set('error', '팔 힘을 켜지 못함')
            return self.state, self.msg
        prev = cur
        steps = core.plan(cur, path, self.grip_cmd, self.speed)
        for i, step in enumerate(steps):
            if self.stop_evt.is_set():
                self.set('stopped', f'{moving} 멈춤')
                return self.state, self.msg
            if step[0] == 'traj':
                for q, _ in step[1]:
                    bad = core.wrap_risk(prev, q)
                    if bad:                                   # 경계를 넘어 한 바퀴 돌 위험 → 움직이지 않음
                        self.alert('이동 거부 (한 바퀴 돌 위험): ' + ' / '.join(bad), 'error')
                        self.set('stopped', '관절이 경계를 넘어가 있음: 손으로 돌려 놓아야 함')
                        return self.state, self.msg
                    prev = q
                ok, why = self.send_traj(step[1])
                if ok:
                    self.grip_cmd = step[1][-1][0]['gripper']
                    if i + 1 < len(steps) and steps[i + 1][0] == 'grip':
                        self.settle(step[1][-1][0])           # 손잡이를 제대로 감싸게 다 선 뒤 쥠
            elif step[0] == 'grip':
                q, sec = step[1], step[2]
                ok, why = self.send_traj([(q, max(0.05, sec))], gripper_only=True)
                if ok:
                    self.grip_cmd = q['gripper']
            else:                                             # wait
                t_end = time.time() + step[1]
                while time.time() < t_end and not self.stop_evt.is_set():
                    time.sleep(0.02)
                ok, why = True, ''
            if not ok:
                self.set('stopped', why or f'{moving} 멈춤')
                if not self.stop_evt.is_set():                # '멈춰'가 아닌 멈춤(부딪힘·시간 초과·컨트롤러 오류)은 화면에도
                    self.alert(f'팔 멈춤: {self.msg}')
                return self.state, self.msg
        self.hold_q = path[-1][0] if path else self.hold_q
        q = self.reader.pose()                                # 잰 자세로만 판단 (모르면 힘 유지)
        if after == 'idle' and self.release_at_home and q is not None and core.at_home(q, core.load()):
            self.torque_set(False)
        self.set(after)
        return self.state, self.msg

    def run_guarded(self, path, moving, after):
        """run_path 가 예외로 죽어도 '움직이는 중'으로 굳지 않게: 팔을 세우고 error."""
        try:
            return self.run_path(path, moving, after)
        except Exception as e:
            self.alert(f'팔 동작 중 오류: {e!r}', 'error')
            self.stop_evt.set()
            gh = getattr(self, 'arm_gh', None)
            if gh is not None:
                gh.cancel_goal_async()                    # 팔을 그 자리에 세움 (그리퍼는 그대로 쥠)
            self.set('error', f'팔 동작 중 오류: {e!r}')
            return self.state, self.msg
        finally:
            self.worker = None

    def begin(self, cmd, req=None):
        """명령 확인 (arm_server.handle 과 같은 규칙). (path, moving, after) 또는 (None, 거절 이유)."""
        req = req or {}
        if self.state == 'offline':
            return None, '팔이 연결되지 않음 (arm_control·USB·12V 확인)'
        if self.busy():
            return None, '아직 움직이는 중'
        d = core.load()
        cur = self.reader.pose()
        if cur is None:
            return None, '팔 상태가 안 옴'
        if cmd in ('support', 'done') and self.state in ('stopped', 'error') and self.kind in ('run', 'policy'):
            return None, '가져와줘 하다 멈춘 상태: "됐어"로 공구부터 정리 (임무 노드)'
        if cmd in ('support', 'done'):
            pts = d.get(self.seq_name) or []
            if not 1 <= self.support_end < len(pts):
                return None, f'받쳐줘 경로 "{self.seq_name}" 가 없거나 짧음'
            full = core.build(pts)
            if cmd == 'support':
                if self.state not in ('idle', 'stopped', 'error'):
                    return None, f'지금({self.state})은 받쳐줘를 할 수 없음'
                return (full[:self.support_end], 'moving_support', 'supporting'), ''
            if self.state not in ('supporting', 'stopped', 'error'):
                return None, f'지금({self.state})은 됐어를 할 수 없음'
            return (full[self.support_end:], 'moving_done', 'idle'), ''
        if cmd == 'home':
            if self.state == 'supporting':
                return (core.build(d[self.seq_name])[self.support_end:], 'moving_done', 'idle'), ''
            if self.state not in ('idle', 'holding', 'stopped', 'error'):
                return None, f'지금({self.state})은 돌아갈 수 없음'
            path, err = core.home_path(d, cur, self.grip_cmd, self.seq_name, self.support_end)
            if err == 'already':
                if self.state != 'idle':
                    if self.release_at_home and not self.holding_tool(cur):
                        self.torque_set(False)
                    self.set('idle')
                return None, 'already'
            if err:
                return None, err
            return (path, 'moving_run', 'idle'), ''
        # run
        if self.state not in ('idle', 'holding', 'stopped', 'error'):
            return None, f'지금({self.state})은 경로를 실행할 수 없음'
        after = req.get('after') or 'holding'
        if after not in ('holding', 'idle'):
            return None, f'after 는 holding 또는 idle: {after}'
        if req.get('open_here'):
            if self.state != 'holding' or self.hold_q is None:
                return None, f'지금({self.state})은 그 자리에서 열 수 없음'
            path = [(dict(self.hold_q, gripper=core.GRIP_OPEN), True)]
        elif req.get('waypoints'):
            path, err = core.direct_path(d, cur, req['waypoints'], self.grip_cmd if self.grip_cmd is not None else cur['gripper'],
                                         setup=bool(req.get('setup')))
            if err:
                return None, err
        else:
            name = req.get('seq', '')
            # 정책이 빈손으로 끝나 칸 위에서 열린 채 holding 이면 '쥐고 있음'이 아님 → 경로를 닫힌 그리퍼로 시작하지 않게 (D40)
            path = core.load_path(d, name, req.get('reverse', False), holding=core.held(self.state, self.kind, self.grip_cmd))
            if path is None:
                return None, f'저장된 경로 없음: {name} (tray_teach.py teach {name})'
            path = core.slice_path(path, req.get('start', 1), req.get('end', 0))
        bad = core.check_limits(path)
        if bad:
            return None, '경계(pan ±103, 나머지 ±98.5) 밖 자세: ' + ', '.join(bad)
        return (path, 'moving_run', after), ''

    # ---------- 서비스·액션 ----------
    def _srv(self, cmd):
        def cb(req, res):
            if cmd == 'stop':
                if self.busy():
                    self.stop_evt.set()
                    res.success, res.message = True, '멈추는 중'
                else:
                    res.success, res.message = True, '움직이는 중이 아님'
                return res
            with self.lock:
                job, why = self.begin(cmd)
                if job is not None:
                    self.kind = 'tray' if cmd in ('support', 'done') else 'run'
                    self.stop_evt.clear()
                    self.worker = threading.Thread(target=self.run_guarded, args=job, daemon=True)
                    self.set(job[1])
                    self.worker.start()
            if job is None and why != 'already':
                self.alert(f'{cmd} 거절 [{self.state}] {why}')
                self.pub_say.publish(String(data=SAY.get(self.state, '지금은 할 수 없어요.')))
            res.success = job is not None or why == 'already'
            res.message = f'{self.state} {why or "시작"}'.strip()
            return res
        return cb

    def on_lend(self, req, res):
        """모방학습 정책 노드가 팔을 빌림(True) / 돌려줌(False). 빌려 간 동안 이 노드는 팔에 아무것도 보내지 않는다."""
        with self.lock:
            if req.data:
                why = core.lend_refusal(self.state, self.busy(), self.kind)
                if why:
                    res.success, res.message = False, why
                    return res
                self.kind, self.lend_t = 'policy', time.time()
                self.set('moving_policy', '정책이 팔을 씀')
                res.success, res.message = True, '빌려줌'
                return res
            if self.state != 'moving_policy':
                res.success, res.message = True, f'빌려준 상태 아님 ({self.state})'
                return res
            self.finish_lend('holding')
            res.success, res.message = True, '돌려받음'
            return res

    def on_lend_alive(self, m):
        if m.data and self.state == 'moving_policy':
            self.lend_t = time.time()

    def finish_lend(self, state, why=''):
        """정책이 끝난 자리를 이 노드의 기억(hold_q·grip_cmd)으로: 쥐고 있으면 꽉(GRIP_FIRM) 그대로 이어감."""
        q = self.reader.pose()
        if q is not None:
            self.hold_q = {m: q[m] for m in core.ARM}
            self.grip_cmd = core.lend_grip_cmd(q['gripper'])
        self.set(state, why)

    def on_run_cancel(self, goal_handle):
        self.stop_evt.set()
        return CancelResponse.ACCEPT

    def on_run(self, gh):
        g = gh.request
        req = {'seq': g.seq, 'reverse': g.reverse, 'start': g.start, 'end': g.end, 'after': g.after, 'open_here': g.open_here, 'setup': g.setup,
               'waypoints': [({m: float(v) for m, v in zip(core.ARM, w.q)}, core.sanitize(float(w.gripper)), w.slow)
                             for w in g.waypoints]}
        result = self.ArmRun.Result()
        with self.lock:
            job, why = self.begin('run', req)
            if job is not None:
                self.kind = 'run'
                self.stop_evt.clear()
                if gh.is_cancel_requested:                    # 시작 전에 온 멈춤도 지키기
                    self.stop_evt.set()
                self.worker = threading.current_thread()
                self.set(job[1])
        if job is None:
            self.alert(f'run 거절 [{self.state}] {why}')
            result.ok, result.state, result.message = False, self.state, why
            gh.abort()
            return result
        fb = self.ArmRun.Feedback()
        fb.state = job[1]
        gh.publish_feedback(fb)
        state, msg = self.run_guarded(*job)
        result.ok, result.state, result.message = state == job[2], state, msg
        if gh.is_cancel_requested:
            gh.canceled()
        elif result.ok:
            gh.succeed()
        else:
            gh.abort()
        return result

    def shutdown(self):
        """끌 때 (arm_server.shutdown): 움직이면 멈추고 끝날 때까지 기다린 뒤, home 이고 공구를 안 쥐었을 때만 힘 OFF.
        그 밖엔 힘 유지 (드라이버 패치로 꺼져도 유지)."""
        self.stop_evt.set()
        t_end = time.time() + 2.0
        while self.busy() and time.time() < t_end:
            time.sleep(0.05)
        if self.busy():
            return
        q = self.reader.pose()
        if q is not None and not self.holding_tool(q) and core.at_home(q, core.load()) and self.torque_any:
            self.torque_set(False, timeout=1.5)


def main():
    # Ctrl+C 를 직접 받음: rclpy 기본 처리는 신호가 오면 바로 ROS 를 닫아서 'home 이면 힘 OFF' 를 못 함
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ArmNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            t = threading.Thread(target=node.shutdown, daemon=True)
            t.start()
            end = time.time() + 2.0
            while t.is_alive() and time.time() < end and rclpy.ok():
                ex.spin_once(timeout_sec=0.05)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
