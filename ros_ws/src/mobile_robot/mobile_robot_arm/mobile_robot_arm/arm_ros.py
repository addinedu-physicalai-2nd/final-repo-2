"""팔 노드(/arm/run) 클라이언트: 임무 노드와 보정 도구(arm_link)가 같이 씀 (ros2_control 버전). 예전 소켓(arm_client.send)과 같은 함수 모양이라 fetch_mission 은 그대로.

  run/wait   → /arm/run (ArmRun 액션, arm_node)
  status     → /arm/state (arm_node 가 10Hz)
  sense/pose → /omx/joint_states, /omx/dynamic_joint_states (arm_sense.JointReader, 표준 토픽)
  stop, home → /arm/stop, /arm/home (Trigger)
mission_node 는 rclpy.spin 하는 스레드가 따로 있고, 이 함수들은 임무 스레드에서 불림 → 미래(future)는 끝날 때까지 기다림.
"""
import math
import time

ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']


def to_waypoints(qs, grip=None):
    """소켓 'run' 의 qs=[{'q': {...}, 'slow': bool}] → ArmWaypoint 인자 [(q5 리스트, 그리퍼 또는 NaN, slow)].
    grip='open' 이면 그리퍼 58(열기), 아니면 NaN = 지금 목표 그대로 (꽉 쥐고 있으면 계속 꽉)."""
    g = 58.0 if grip == 'open' else 10.0 if grip == 'firm' else math.nan   # firm = 꽉 쥐기 (넣어줘에서 받을 때, D55)
    return [([float(w['q'][m]) for m in ARM], float(w['q'].get('gripper', g)) if w.get('keep_grip') else g, bool(w.get('slow', False)))
            for w in qs]   # keep_grip: 점에 적힌 그리퍼 값 그대로 (찍어 둔 칸 위 자세로 갈 때, D54)


def wait_future(fut, timeout=None, stop=None):
    t_end = None if timeout is None else time.time() + timeout
    while not fut.done():
        if stop is not None and stop():
            return False
        if t_end is not None and time.time() > t_end:
            return False
        time.sleep(0.01)
    return True


class RosArm:
    def __init__(self, node):
        from rclpy.action import ActionClient
        from std_srvs.srv import Trigger
        from mobile_robot_arm.arm_sense import JointReader
        from mobile_robot_interfaces.action import ArmRun
        from mobile_robot_interfaces.msg import ArmWaypoint
        self.node, self.ArmRun, self.ArmWaypoint, self.Trigger = node, ArmRun, ArmWaypoint, Trigger
        self.ac = ActionClient(node, ArmRun, '/arm/run')
        self.cli = {n: node.create_client(Trigger, f'/arm/{n}') for n in ('stop', 'home')}
        self.reader = JointReader(node)
        self.gh = self.res = None
        self.started = False

    def state(self):
        return self.node.arm_topic or 'offline'

    def run(self, seq, after, reverse=False, start=1, qs=None, grip=None, open_here=False, setup=False, end=0):
        """(ok, msg). 받아들여져 움직이기 시작하면 바로 True (끝은 wait)."""
        if not self.ac.wait_for_server(timeout_sec=2.0):
            return False, '팔 노드(/arm/run) 없음'
        goal = self.ArmRun.Goal()
        goal.seq, goal.reverse, goal.start, goal.after, goal.open_here = seq or '', bool(reverse), int(start or 1), after, bool(open_here)
        goal.setup = bool(setup)
        goal.end = int(end or 0)                          # 0 = 끝까지 (D40: 칸 위 3번까지만)
        for q5, g, slow in to_waypoints(qs or [], grip):
            goal.waypoints.append(self.ArmWaypoint(q=q5, gripper=g, slow=slow))
        self.started = False

        def fb(m):
            self.started = True
        fut = self.ac.send_goal_async(goal, feedback_callback=fb)
        if not wait_future(fut, 3.0) or not fut.result().accepted:
            return False, '팔 노드가 받지 않음'
        self.gh = fut.result()
        self.res = self.gh.get_result_async()
        t_end = time.time() + 3.0                         # 거절이면 결과가 바로 옴, 시작이면 피드백이 옴
        while time.time() < t_end and not self.started and not self.res.done():
            time.sleep(0.01)
        if self.res.done() and not self.started:
            r = self.res.result().result
            if r.ok:                                      # 아주 짧은 동작: 결과가 피드백보다 먼저 옴 (끝난 상태는 wait/status 가 봄)
                return True, ''
            self.gh = self.res = None
            return False, r.message
        return True, ''

    def wait(self, cancelled):
        """끝날 때까지. 끝난 상태 ('holding' / 'idle' / 'stopped' / 'error' / 'offline'). 멈춤이면 목표 취소.
        팔 노드가 죽어 결과가 안 오면(/arm/state 가 5초 넘게 끊김) 'offline' 로 끝냄 → 임무는 실패로 정리."""
        res, gh = self.res, self.gh
        if res is None:
            return self.state()
        sent_cancel, last_seen = False, time.time()
        while not res.done():
            if cancelled() and not sent_cancel:
                gh.cancel_goal_async()
                sent_cancel = True
            if time.time() - getattr(self.node, 'arm_topic_t', time.time()) < 1.0:
                last_seen = time.time()
            elif time.time() - last_seen > 5.0:
                gh.cancel_goal_async()
                self.gh = self.res = None
                return 'offline'
            time.sleep(0.05)
        r = res.result().result
        self.gh = self.res = None
        return r.state or self.state()

    def call(self, name):
        c = self.cli[name]
        if not c.wait_for_service(timeout_sec=1.0):
            return {'ok': False, 'msg': f'/arm/{name} 없음'}
        fut = c.call_async(self.Trigger.Request())
        if not wait_future(fut, 3.0):
            return {'ok': False, 'msg': '응답 없음'}
        r = fut.result()
        return {'ok': r.success, 'msg': r.message.split(' ', 1)[1] if ' ' in r.message else r.message}

    def stop(self):
        gh = self.gh                                      # 임무 스레드가 None 으로 바꿀 수 있어서 먼저 잡아 둠
        if gh is not None:
            gh.cancel_goal_async()
        return self.call('stop')

    def sense(self):
        return self.reader.sense()

    def pose(self):
        return self.reader.sense().get('q')
