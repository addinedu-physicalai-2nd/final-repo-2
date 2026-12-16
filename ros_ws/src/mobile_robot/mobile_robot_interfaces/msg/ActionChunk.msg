# 정책 동작 묶음 (12-10, C++ 전환 ②). 파이썬 정책 노드(추론) → C++ policy_executor (실행).
# actions[0] = stamp 시각에 할 동작, actions[i] = stamp + i·dt. 새 묶음이 오면 옛 묶음을 바꿈 (stamp 가 더 이른 묶음은 버림).
# 파이썬이 잠깐 늦어도 C++ 가 '앞으로 할 동작'을 제때 이어서 실행 → 팔이 끊기지 않음 (LeRobot 비동기 추론의 동작 큐와 같은 생각).
builtin_interfaces/Time stamp
float64 dt                 # 동작 사이 간격 [s] (= 1 / (15 Hz × 배속))
string[] joint_names       # joint1~5, gripper_joint_1
float64[] data             # 행 우선, 동작 수 × joint_names 수 [rad]
uint32 seq
