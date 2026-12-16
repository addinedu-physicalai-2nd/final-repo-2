# orchestrator.py → openarm_robot 이식 정리 (2026-12-15, C++ 전환 12-16)

## 파일 대응
| 원본 (로봇 PC `~/dev_ws/edu_openarm`) | 옮긴 곳 |
|---|---|
| orchestrator.py `Robot.use / move_many / gripper / mean_effort` | arm/src/arm_node.cpp (skill: mode, joint, both, offset, grip) |
| cartesian.py (FK → 기울기 유지 경유점 → compute_cartesian_path → 남은 구간 관절 이동) | arm_node skill `cartesian`. 같은 계산을 C++ 로, move_group 서비스(`/compute_fk`, `/compute_cartesian_path`)를 직접 부르고 궤적은 JTC 로 실행 |
| orchestrator.py `pour` (right_decline − right_cart_above 를 지금 자세에 더하기) | arm_node skill `tilt` (C++) |
| orchestrator.py `Robot.pick` (venv 에서 policy 실행, Enter/q, 자동 정지) | policy/policy_node.py (PolicyRun, **Python 유지**) |
| orchestrator.py `main` 1~8단계, 2·3 동시, 5·6 겹치기, CSV 기록 | mission/src/mission_node.cpp (LoadTool) |
| (새로) main_service 연결 | link/src/link_node.cpp |
| save_pose, pose_tuner, go_pose_forward, reset_cycle, cartesian, orchestrator, offline_eval, first_frames | tools/scripts (그대로. 상위 노드 끄고 단독으로 써도 됨) |

## 인터페이스
- 밖으로: `factory_interfaces` 만 (`/openarm/task/command` · `/openarm/task/event` · `/openarm/state`). type 은 `load_tool`, `cancel`
- **LoadTool.action** (link → mission): tool, slot / 결과 ok, state, message / 피드백 stage(picking·handover·release·to_cart·pouring·returning), step, progress
- **PolicyRun.action** (mission → policy): tool, ckpt, timeout_sec, auto_stop / 결과 finger(잡기 판정)
- **ArmMove.action** (mission → arm): skill 하나로 여러 기술. 팔마다 따로 잠가서 왼팔·오른팔 goal 동시 실행 가능 (5단계 Cartesian 중에 왼팔 복귀)

## 바뀐 것
- (12-16) link·mission·arm·perception 을 C++ 로. policy·tools 는 Python. action 인터페이스는 그대로라 섞어 써도 됨
- (12-16) Cartesian 은 파이썬 스크립트를 따로 띄우지 않고 arm_node 안에서 move_group 서비스 호출 → 가상환경 분리 우회가 필요 없어짐.
  속도는 받은 궤적의 시간을 `1/speed` 배로 늘려서 맞춤 (cartesian.py 의 velocity scaling 과 같은 효과). MoveIt 이름(base_frame·group·tcp)은 yaml 에서 지정
- Enter 확인 없음. 시험할 때는 `until_step` (4 = 전달까지) 또는 tools/scripts/orchestrator.py 를 그대로 사용
- safety_filter 는 policy_node 가 정책 실행마다 켰다 끔 (`own_safety_filter`). 컨트롤러 전환 뒤 예전 명령을 붙잡던 문제(재시작 필요) 대신
- 공구 id 이름 표 `tool_models` (모바일 칸 id `driver` → 모델 `screwdriver`)

## 로봇 없이 시험 (tests/sim)
```bash
export ROS_DOMAIN_ID=51
python3 tests/sim/fake_skills.py --delay 0.5 &          # 가짜 arm_node/move, policy_node/run
ros2 run openarm_robot_mission mission_node &
ros2 run openarm_robot_link link_node &
ros2 run openarm_robot_tools robot_cli load hammer       # ACCEPTED → RUNNING(stage) … → SUCCEEDED
python3 tests/sim/fake_skills.py --fail cartesian        # 실패 흐름
```

## 아직 / 확인할 것
- C++ 노드는 아직 빌드·실물 확인 전 (코드 작성 환경에 ROS 가 없음). 처음엔 `until_step: 4` 부터, Cartesian 은 판을 비우고
- yaml 의 MoveIt 이름(base_frame, group, tcp)이 교안과 같은지
- policy 시작 신호: 지금은 켠 뒤 `start_delay_s` 기다렸다 Enter. policy 가 준비 로그를 내면 그걸 보고 보내도록
- 전달 때 공구가 서빙판에서 튕겨 떨어짐 (충격), right_decline 이 모바일 칸 정확한 위치에 붓는지
- 왼쪽 도킹 모바일에서 집어 제자리로 (`store_tool` 쪽): 모바일 칸 집기 ACT 데이터 새로 녹화 (공구 위치·방향 다양하게)
- 적재 확인: perception 탑캠 또는 /mobile/slots 로 붓기 성공 판정
- Local HMI (assembly 처럼 link 에 웹 화면) 는 필요하면 추가
