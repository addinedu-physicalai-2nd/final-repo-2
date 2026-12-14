# mobile_robot_policy_executor (C++, 12-10 D75)

ACT 잡기의 **실행** 부분. 파이썬 정책 노드(`il_policy_node.py --executor cpp`)는 추론만 하고 `/arm/policy_chunk`(ActionChunk)를 보냄.
이 노드가 45 Hz(배속 곱)로 지금 시각의 동작을 따라가며 파이썬 `il_grasp.grasp` 와 같은 안전 검사·쥠 고정 후 `/omx/arm_controller/joint_trajectory` 에 한 점씩.

- 판단: `grasp_core` (ROS 없음). 정답 = 파이썬 → `python3 tests/grasp_golden.py` → `test/grasp_golden.json` → `colcon test` 의 `test_grasp_core`.
- 액션 `/arm/policy_exec` (PolicyExec): 결과 held / too_deep / too_far / timeout / slow / stopped / error.
- 혼자 보는 멈춤: `/robot/stop_lock`, 취소, `/arm/state` ≠ moving_policy, 관절 값 0.5초 끊김, 새 묶음 1초 없음 → 그 자리 유지 한 점 (힘 안 뺌).
- 실행: `ros2 run mobile_robot_policy_executor policy_executor` (robot 켠 뒤, 빈 터미널). 되돌리기 = 정책 노드를 `--executor py` 로.
