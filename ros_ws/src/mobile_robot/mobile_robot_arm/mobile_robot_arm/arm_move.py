"""ros2_control 로 팔 움직이기 (3단계 시험용). arm_control.launch.py torque:=true motion:=true 가 켜져 있어야 함.

  ros2 run mobile_robot_arm arm_move nudge joint1 0.15      # 관절 하나를 0.15 rad 움직였다가 되돌림 (최대 0.3)
  ros2 run mobile_robot_arm arm_move path pick_slot1        # mobile_robot_arm/config/tray_seq.json 경로 재생 (팔 관절만, 그리퍼는 그대로)
  ros2 run mobile_robot_arm arm_move path pick_slot1 --reverse
  ros2 run mobile_robot_arm arm_move path pick_slot1 --speed 0.5   # 두 배 느리게 (1.0 넘게는 안 됨)

안전
  - 속도·모양은 지금 팔 서버(tray_teach.move)와 같게: 점마다 멈췄다 출발(시작·끝 속도 0),
    구간 시간 = max(0.6 s, 가장 많이 움직이는 관절 / 속도), 속도 20 단위/s (천천히 점은 5).
  - 시작점이 지금 자세에서 10 단위(≈18°) 넘게 멀면 거부 (경로 첫 점까지 크게 날아가지 않게).
  - 어떤 목표도 ±π(LeRobot ±100) 밖이면 거부 (엔코더 경계, D11).
  - Ctrl+C = 목표 취소 → arm_controller 가 그 자리에 세움 (힘 유지).
"""
import argparse
import json
import math
import os
import sys
import time

from mobile_robot_arm import topics
from mobile_robot_arm.joint_units import JOINTS, lerobot_to_rad

SEQ_FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
NAMES = [JOINTS[m] for m in ARM]                        # joint1..joint5
UNIT = math.pi / 100                                    # LeRobot 1 단위 [rad]
VEL_NORMAL, VEL_FINE = 20.0 * UNIT, 5.0 * UNIT          # rad/s (tray_teach 와 같음)
MIN_SEG = 0.6
START_TOL = 10.0 * UNIT
NUDGE_MAX = 0.3
LIMITS = [math.pi * 1.03] + [math.pi * 0.985] * 4       # pan ±103, 나머지 ±98.5 (arm_core.hard, D26)


def path_points(seq, name, reverse=False):
    """저장된 경로 → [(관절 rad 리스트 joint1..5, 천천히?)]. tray_teach 와 같은 '천천히' 표시."""
    pts = seq.get(name)
    if not pts:
        raise ValueError(f'경로 없음: {name}')
    out = [([lerobot_to_rad(m, w['q'][m]) for m in ARM], bool(w.get('slow', False))) for w in pts]
    return out[::-1] if reverse else out


def timeline(start, points, speed=1.0):
    """[(목표, 천천히?)] → [(목표, 도착 시각 s)]. 구간마다 가장 많이 움직이는 관절 기준."""
    speed = min(1.0, max(0.1, speed))
    t, cur, out = 0.0, list(start), []
    for q, slow in points:
        d = max(abs(a - b) for a, b in zip(q, cur))
        t += max(MIN_SEG, d / (VEL_FINE if slow else VEL_NORMAL)) / speed
        out.append((list(q), round(t, 3)))
        cur = q
    return out


def check(start, plan):
    """문제 있으면 이유 문자열, 없으면 ''."""
    if not plan:
        return '점이 없음'
    first = plan[0][0]
    far = [f'{n} {math.degrees(a - b):+.0f}°' for n, a, b in zip(NAMES, first, start) if abs(a - b) > START_TOL]
    if far:
        return '시작점이 지금 자세에서 멂: ' + ', '.join(far)
    for q, _ in plan:
        bad = [n for n, v, lim in zip(NAMES, q, LIMITS) if abs(v) > lim]
        if bad:
            return '경계(pan ±103, 나머지 ±98.5) 밖 목표: ' + ', '.join(bad)
    return ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['nudge', 'path'])
    ap.add_argument('args', nargs='+')
    ap.add_argument('--reverse', action='store_true')
    ap.add_argument('--speed', type=float, default=1.0)
    a = ap.parse_args()

    import rclpy
    from rclpy.action import ActionClient
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node('arm_move')
    js = {}
    node.create_subscription(JointState, topics.JOINT_STATES, lambda m: js.update(zip(m.name, m.position)), 10)
    t_end = time.time() + 3.0
    while not all(n in js for n in NAMES) and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not all(n in js for n in NAMES):
        sys.exit('/omx/joint_states 가 안 옴 (arm_control.launch.py torque:=true motion:=true)')
    start = [js[n] for n in NAMES]

    if a.cmd == 'nudge':
        j, d = a.args[0], float(a.args[1])
        if j not in NAMES:
            sys.exit(f'관절은 {NAMES} 중 하나')
        if abs(d) > NUDGE_MAX:
            sys.exit(f'nudge 는 최대 {NUDGE_MAX} rad')
        moved = list(start)
        moved[NAMES.index(j)] += d
        plan = timeline(start, [(moved, True), (start, True)], a.speed)
    else:
        try:
            with open(SEQ_FILE) as f:
                plan = timeline(start, path_points(json.load(f), a.args[0], a.reverse), a.speed)
        except (OSError, ValueError) as e:
            sys.exit(str(e))
    why = check(start, plan)
    if why:
        sys.exit('거부: ' + why)

    ac = ActionClient(node, FollowJointTrajectory, topics.ARM_FJT)
    if not ac.wait_for_server(timeout_sec=3.0):
        sys.exit('arm_controller 없음 (motion:=true 로 켰나)')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = NAMES
    for q, t in plan:
        p = JointTrajectoryPoint(positions=q, velocities=[0.0] * len(q))   # 점마다 멈춤 = 부드럽게 출발·정지
        p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        goal.trajectory.points.append(p)
    print(f'{len(plan)}개 점, {plan[-1][1]:.1f}s. Ctrl+C = 그 자리에 멈춤')
    fut = ac.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut)
    gh = fut.result()
    if not gh or not gh.accepted:
        sys.exit('arm_controller 가 거절')
    res = gh.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, res)
        r = res.result().result
        print('끝' if r.error_code == 0 else f'멈춤: {r.error_code} {r.error_string}')
    except KeyboardInterrupt:
        gh.cancel_goal_async()
        t_end = time.time() + 1.0
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
        print('취소 → 그 자리에 멈춤 (힘 유지)')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
