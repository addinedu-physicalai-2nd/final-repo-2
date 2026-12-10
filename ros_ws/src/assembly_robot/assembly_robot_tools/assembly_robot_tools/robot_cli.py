"""옆: 터미널에서 셀 다루기 (도메인 52)
  robot_cli assemble [작업ID]                     # 조립 1개 요청 (큐에 쌓임)
  robot_cli start | stop | resume | cancel        # 자동 반복 / 정지(단계 마치고, 부품 쥔 채) / 이어서 / 취소(정지 중이면 지금 작업도)
  robot_cli state                                 # mission 상태 한 번
  robot_cli slots                                 # 탑캠 칸 판정
  robot_cli arm <left|right|both> <pose> [slot] [slot2]   # 예: arm both pick 1 1 / arm right grip open
  robot_cli policy <combine|place> [target]       # 정책 한 단계
  robot_cli release                               # 결합 중 왼팔 놓기 강제 (o 키)
  robot_cli record start | stop                   # 탑캠 녹화 (단계 표시, 5 사이클마다 새 파일)
녹화·변환·티칭 보정은 share/assembly_robot_tools/scripts/ 의 omx_*.py (원본 그대로)"""
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from assembly_robot_interfaces.action import ArmMove, PolicyRun
from assembly_robot_interfaces.srv import DetectSlots


def run_action(node, client, goal):
    if not client.wait_for_server(timeout_sec=5.0):
        print('액션 서버 없음')
        return
    f = client.send_goal_async(goal, feedback_callback=lambda fb: print('  ...', fb.feedback))
    rclpy.spin_until_future_complete(node, f)
    gh = f.result()
    if not gh.accepted:
        print('거부됨 (그 팔/정책이 다른 일 중)')
        return
    r = gh.get_result_async()
    rclpy.spin_until_future_complete(node, r)
    print(r.result().result)


def main(args=None):
    argv = sys.argv[1:]
    if not argv:
        print(__doc__)
        return
    rclpy.init(args=args)
    node = Node('robot_cli')
    cmd = argv[0]
    try:
        if cmd == 'record':
            cmd = 'record_' + (argv[1] if len(argv) > 1 else 'start')
        if cmd == 'assemble' and len(argv) > 1:
            cmd = 'assemble ' + argv[1]
        if cmd.split()[0] in ('assemble', 'start', 'stop', 'resume', 'once', 'cancel', 'release', 'record_start', 'record_stop'):
            topic = '/policy_node/command' if cmd in ('release', 'record_start', 'record_stop') else '/mission/command'
            pub = node.create_publisher(String, topic, 10)
            t0 = time.time()
            while pub.get_subscription_count() == 0 and time.time() - t0 < 5.0:   # 받는 쪽이 붙을 때까지
                rclpy.spin_once(node, timeout_sec=0.1)
            if pub.get_subscription_count() == 0:
                print(f'{topic} 받는 노드가 없음 (ROS_DOMAIN_ID=52, launch 확인)')
                return
            time.sleep(0.3)
            pub.publish(String(data=cmd))
            time.sleep(0.2)
            print(f'{topic} ← {cmd}')
        elif cmd == 'state':
            got = []
            qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, '/mission/state', lambda m: got.append(m.data), qos)
            t0 = time.time()
            while not got and time.time() - t0 < 3.0:
                rclpy.spin_once(node, timeout_sec=0.1)
            print(got[-1] if got else '상태 없음 (mission_node 확인)')
        elif cmd == 'slots':
            c = node.create_client(DetectSlots, 'detect_slots')
            c.wait_for_service(timeout_sec=5.0)
            f = c.call_async(DetectSlots.Request(frames=12))
            rclpy.spin_until_future_complete(node, f)
            print(f.result().message)
        elif cmd == 'arm':
            g = ArmMove.Goal(arm=argv[1], pose=argv[2])
            rest = argv[3:]
            if g.pose == 'grip' and rest:
                g.gripper = rest[0]
            else:
                if len(rest) > 0:
                    g.slot = int(rest[0])
                if len(rest) > 1:
                    g.slot2 = int(rest[1])
            run_action(node, ActionClient(node, ArmMove, 'arm_move'), g)
        elif cmd == 'policy':
            g = PolicyRun.Goal(policy_name=argv[1], target_slot=int(argv[2]) if len(argv) > 2 else -1)
            run_action(node, ActionClient(node, PolicyRun, 'policy_run'), g)
        else:
            print(__doc__)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
