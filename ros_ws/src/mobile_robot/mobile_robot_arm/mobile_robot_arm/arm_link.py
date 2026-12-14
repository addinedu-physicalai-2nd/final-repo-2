"""보정 도구(give_sweep·pull_probe·reach_measure)의 팔 연결: 예전 소켓 send(cmd, **kw) 와 같은 모양의 call.

켤 때 팔 노드(/arm/run)가 있으면 ros2_control(기본), 없으면 예전 팔 서버 소켓(robot arm_backend:=lerobot).
  status → {'ok', 'state'}          (/arm/state)
  sense  → {'grip_pos', 'q', 'cur', 'grip_temp'}  (/omx/joint_states 등)
  run    → {'ok', 'msg'}            (/arm/run 액션: seq·reverse·start·qs·grip·open_here·setup·after) — 끝은 status 로 기다림
  stop, home → {'ok', 'msg'}
ros2_control 에 없는 것(jog·track: give_setup 전용)은 거절 → give_setup 은 lerobot 로 켜서.
node 는 도구가 만든 노드 (spin 은 도구의 스레드가 함).
"""
import time


def make_call(node, wait=2.0):
    """(call, 'ros2_control' 또는 'lerobot')."""
    from rclpy.action import ActionClient
    from mobile_robot_interfaces.action import ArmRun
    probe = ActionClient(node, ArmRun, '/arm/run')
    if probe.wait_for_server(timeout_sec=wait):
        probe.destroy()
        return _ros_call(node), 'ros2_control'
    probe.destroy()
    from mobile_robot_arm.arm_client import send
    return send, 'lerobot'


def _ros_call(node):
    from std_msgs.msg import String
    from mobile_robot_arm.arm_ros import RosArm
    node.arm_topic, node.arm_topic_t = None, 0.0

    def on_state(m):
        node.arm_topic, node.arm_topic_t = m.data, time.time()
    node.create_subscription(String, '/arm/state', on_state, 10)
    arm = RosArm(node)
    last = {'state': None, 't': 0.0}
    t_end = time.time() + 3.0                        # 첫 /arm/state·관절 값이 올 때까지 (안 기다리면 바로 'offline')
    while time.time() < t_end and (node.arm_topic is None or not arm.reader.fresh()):
        time.sleep(0.05)

    def call(cmd, **kw):
        if cmd == 'status':
            # 보낸 동작이 아직 안 끝났으면 액션 결과를 믿음 (/arm/state 는 0.1초 늦을 수 있어 '예전 holding' 을 볼 수 있음)
            res = arm.res
            if res is not None:
                if not res.done():
                    return {'ok': True, 'state': 'moving_run'}
                arm.gh = arm.res = None
                last['state'], last['t'] = res.result().result.state, time.time()
            if last['state'] and time.time() - last['t'] < 0.5:
                return {'ok': True, 'state': last['state']}
            st = node.arm_topic if time.time() - node.arm_topic_t < 2.0 else 'offline'
            return {'ok': st != 'offline', 'state': st}
        if cmd == 'sense':
            return arm.sense()
        if cmd == 'run':
            ok, msg = arm.run(kw.get('seq', ''), kw.get('after', 'holding'), reverse=kw.get('reverse', False),
                              start=kw.get('start', 1), qs=kw.get('qs'), grip=kw.get('grip'),
                              open_here=kw.get('open_here', False), setup=kw.get('setup', False))
            return {'ok': ok, 'msg': msg}
        if cmd in ('stop', 'home'):
            return arm.call(cmd) if cmd == 'home' else arm.stop()
        return {'ok': False, 'msg': f"'{cmd}' 는 ros2_control 팔에 없음 (give_setup 은 robot arm_backend:=lerobot 로)"}
    return call
