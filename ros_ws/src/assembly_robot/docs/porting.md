# omx_cell_infer.py → assembly_robot 이식 정리 (2026-12-08)

## 파일 대응
| 원본 | 옮긴 곳 |
|---|---|
| omx_left/right_pickplace: fk, ik, ik_pos, line/arc/route_points, solve_up, 받침대·트레이 영역 | arm/src/core (C++, arm_core 라이브러리, ROS 없음) |
| bi_record.ready_poses, right_pickplace.plan, cell_infer 설정부(소켓·플러그 높이 보정, 속도 배율) | arm_core `make_plan()` |
| cell_infer: left_pick, right_pick, hop_points, right_route_to, left_to_ready, pick_both, place_go_near | arm_core `CellSkills` + arm_node |
| bi_record.ArmIO (send/send_points/grip/grip_hold), cell_infer.SagArm | arm/src/arm_io.cpp (도메인별 rclcpp Context) |
| cell_infer.insert_takeover | arm_node `insert_ik` |
| cell_infer.run_stage, PolicyClient, prep_image | policy/policy_node.py |
| omx_policy_server.py, omx_insert_train.py | policy/scripts (그대로, il_venv 에서 실행) |
| bi_record.Cam | policy_node 안 (카메라 3대를 정책 노드가 직접 읽음, 원본과 같게. 탑캠만 15 Hz 로 /camera/top/image_raw 에 내보냄) |
| omx_slot_cam.scores, cell_infer.detect_slots | perception_node (C++, 탑캠 토픽 구독. source:=device 면 직접 읽음) |
| cell_infer 메인 루프 (auto-pick 사이클, 겹치기) | mission_node (C++) |
| omx_bi_record, omx_bi_to_lerobot, omx_slot_cam, omx_teach_shift, omx_cell_infer(녹화 모드) | tools/scripts (그대로) |

## 인터페이스 (팀 제안에서 늘린 것)
- **ArmMove.action**: 제안 필드(arm, pose, gripper) 유지 + `slot`, `slot2`, `filled[]`, `grip_value`, `values[]` / 결과 `held_slot`, `grip_touch`, `q[]`
  - pose: home, ready, pick, place_near, join_left, grip, insert_ik, sync
- **PolicyRun.action**: + `target_slot` (목표 칸을 입력으로 받는 place 정책), 피드백 `phase`, `insert_p`
- **DetectSlots.srv** (새로): 탑캠 칸 판정 socket/plug/product 5칸씩
- 토픽: `/mission/command`, `/mission/state`(JSON), `/mission/log`(명령을 안 받은 이유·수동 동작 결과, `!` 로 시작 = 거절 → HMI 로그·알람), `/link/command`, `/policy_node/command`(release/pause/resume/next/abort),
  `/camera/{top,left_wrist,right_wrist}/image_raw`, `arm_grip_state`(그리퍼 명령·하한)

## 도메인
- 외부 52: link, mission, arm_node(액션 서버), policy_node(액션 서버), perception
- 내부 96/97: arm_node·policy_node 가 각각 따로 Context 를 만들어 팔로워에 직접 붙음
  (arm_node = FollowJointTrajectory, policy_node = /leader/joint_trajectory 30 Hz)
- 정책·텔레옵이 명령 토픽에 보내면 arm_node 가 받아서 다음 IK 를 측정값에서 시작 (원본의 `arm_cmd = None`)

## 실행 순서
```bash
ros2 launch assembly_robot_arm_control followers.launch.py      # 1) 팔로워 (계속 켜 둠)
python share/assembly_robot_policy/scripts/omx_policy_server.py --bi ... --place ... --insert-model ...   # 2) il_venv
ros2 launch assembly_robot_bringup assembly.launch.xml           # 3) 상위
ros2 run assembly_robot_tools robot_cli start                    # 4) 사이클 시작 (stop / resume / once)
```

## 로봇 없이 시험 (tests/sim)
```bash
ROS_DOMAIN_ID=96 python3 tests/sim/fake_follower.py &   # 궤적을 20배 빠르게 재생
ROS_DOMAIN_ID=97 python3 tests/sim/fake_follower.py &
python3 tests/sim/fake_policy_server.py &
# arm_node, perception_node(-p fake:=true), policy_node(-p release:=policy), mission_node, link_node → robot_cli start
```
2026-12-08: 가짜 팔로워·정책으로 판정 → 두 팔 집기 → combine → 칸 위로(왼팔 미리 집기) → place 를 겹치기로 10 사이클 넘게 돌림, stop 정상.

## 아직 안 옮긴 것 / 확인할 것
- place_mode=policy 의 place_takeover (기본 near 에서는 안 씀), place_shift·right_shift (기본 0)
- 녹화 모드(--record)는 tools/scripts/omx_cell_infer.py 그대로 씀 (상위 노드 끄고)
- 키보드(→ ← space o) 대신 `/policy_node/command`, `/mission/command`
- followers.launch.py 의 리더 런치 파일 이름 확인 (실물 티칭 숫자 비교는 끝: tests/parity)
- 결합·놓기 중단 시 원본은 Enter 대기 → mission 은 `paused` 상태에서 `resume` 대기

## 바뀐 것 (12-08 실물 1차)
- 정책 입력 영상을 ROS 토픽(640×480×3대×30 Hz)으로 받으니 정책 실행이 버벅이고 결합 실패 → 정책 노드가 카메라를 직접 읽게 되돌림 (`cameras: own`)
- robot_cli 가 받는 노드가 붙을 때까지 기다렸다가 명령 보냄 (start 를 놓치던 문제)

## 명령 모드 + Local HMI (12-09)
- mission 기본 = 명령 대기. `assemble [작업ID]` 한 번에 조립 1개, 여러 개면 큐. 다음 작업이 있을 때만 왼팔 미리 집기(겹치기)
  - 자동 반복은 `start`, 멈춤 `stop`(큐 비움), 재개 `resume`, 대기 작업 취소 `cancel`
- link_node = Local HMI 웹 서버 (cpp-httplib): 브라우저 `http://<노트북 IP>:8080`
  - 왼쪽: 탑캠 실시간 (policy_node 가 10 Hz JPEG `/camera/top/image_raw/compressed` 로 내보냄, 정책 중에도)
  - 오른쪽: 지금 하는 일 (관제·모바일 현장 화면과 같은 세로 단계 목록: 끝난 단계 ✓와 걸린 초, 지금 단계 "하는 중 N초", 부품 대기 호박, 오류·확인 빨강, 정지는 "여기부터 재개". 배달은 "완성품 k번째 싣기" 목록)
  - 트레이 점유(소켓·플러그·완성품), 작업 큐, 버튼(조립 요청·자동 반복·재개·취소·왼팔 놓기·정지), 로그
- 데이터 흐름: HMI 입력 → link → mission (서버 안 거침) / 결과: mission 상태 → HMI + (TODO) 메인 서버 → 관제 UI
- 로봇 없이 화면 확인: tests/sim 의 fake_follower ×2, fake_policy_server, fake_topcam(녹화 영상 재생) + 노드들
