"""팔 힘 끄기는 home 에서만 (ros2_control 용). 지금 팔 서버(LeRobot)의 규칙과 같음: home 이면 힘 OFF, 아니면 유지.

  ros2 run mobile_robot_arm arm_torque off       # home 이면 힘 OFF, 아니면 거절
  ros2 run mobile_robot_arm arm_torque status    # 지금 home 인지, 관절별 차이

home = mobile_robot_arm/config/tray_seq.json 경로의 첫 점 (tray_teach 와 같음), 허용 = 관절마다 10 (LeRobot 단위, ≈18°).
힘 켜기는 여기서 하지 않는다: 켤 때는 arm_control.launch.py torque:=true (드라이버가 목표 = 지금 자세로 맞춘 뒤 켬).
"""
import json
import math
import os
import sys
import time

from mobile_robot_arm.joint_units import JOINTS, lerobot_to_rad

SEQ_FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
HOME_TOL = 10.0 * math.pi / 100            # LeRobot 10 단위 = 0.314 rad
from mobile_robot_arm import topics  # noqa: E402

SRV = topics.TORQUE_SRV


def home_rad(seq):
    for name in ('cycle', 'pick_slot1', 'pick_slot2', 'pick_driver', 'pick'):
        if seq.get(name):
            q = seq[name][0]['q']
            return {JOINTS[m]: lerobot_to_rad(m, q[m]) for m in ARM}
    return None


def home_errors(js, home):
    """{로보티즈 관절: 지금 − home [rad]}. 관절이 /omx/joint_states 에 없으면 None."""
    return {j: (js[j] - h) if j in js else None for j, h in home.items()}


def at_home(errs, tol=HOME_TOL):
    return all(e is not None and abs(e) < tol for e in errs.values())


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'status'
    if cmd not in ('off', 'status'):
        sys.exit('사용: arm_torque off | status')
    try:
        with open(SEQ_FILE) as f:
            home = home_rad(json.load(f))
    except (OSError, ValueError) as e:
        sys.exit(f'home 을 모름 ({SEQ_FILE}): {e}')
    if not home:
        sys.exit('home 을 모름: tray_seq.json 에 경로가 없음')

    import rclpy
    from sensor_msgs.msg import JointState
    from std_srvs.srv import SetBool
    rclpy.init()
    node = rclpy.create_node('arm_torque')
    got = {}
    node.create_subscription(JointState, topics.JOINT_STATES, lambda m: got.update(zip(m.name, m.position)), 10)
    t_end = time.time() + 3.0
    while not got and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        sys.exit('/omx/joint_states 가 안 옴 (arm_control.launch.py 가 켜져 있나)')
    errs = home_errors(got, home)
    for j, e in errs.items():
        print(f'  {j}: home 과 {"?" if e is None else f"{math.degrees(e):+.1f}°"}')
    ok = at_home(errs)
    print('home 에 있음' if ok else 'home 이 아님')
    if cmd == 'status':
        return
    if not ok:
        sys.exit('거절: home 이 아니라 힘을 빼면 팔이 떨어짐. 먼저 home 으로 보낼 것.')
    cli = node.create_client(SetBool, SRV)
    if not cli.wait_for_service(timeout_sec=2.0):
        sys.exit(f'{SRV} 없음')
    fut = cli.call_async(SetBool.Request(data=False))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
    r = fut.result()
    print('팔 힘 OFF' if r and r.success else f'실패: {r.message if r else "응답 없음"}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
