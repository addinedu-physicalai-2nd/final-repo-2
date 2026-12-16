# mobile_robot_link — 팀 서버 ↔ 모바일 통역 (12-14)

조립 셀 `assembly_robot_link` 와 같은 역할: 팀 공용 메시지(`factory_interfaces`)로 받은 일을 모바일 안쪽 명령으로 바꾸고, 결과를 돌려줌.
**음성 명령(command_node)과 같은 길**로 움직임 → 서버로 와도 말로 와도 똑같이 동작.

| TaskCommand.type | 안쪽 동작 | 끝 (TaskEvent) |
|---|---|---|
| `fetch_tool` (tool, slot) | 잠금 풀기 → `/mission/request {"cmd":"fetch",…,"task_id"}` | `/mission/event` done → SUCCEEDED / failed → FAILED / stopped → CANCELED |
| `store_tool` (slot 또는 tool) | `/mission/request {"cmd":"store",…,"task_id"}` | 같음 |
| `arm_home` | `/mission/request {"cmd":"home","task_id"}` (멈춘 상태면 정리 후 home) | 같음 |
| `support_tray` | `/arm/support` | 받치는 동안 RUNNING ("됐어로 끝") → confirm(됐어)·음성 "됐어"로 정리 → `/arm/state` idle 이면 SUCCEEDED (12-14 팀 연동 시험) |
| `come_to_person` | `/person/select` → `/follow/enable true` | `/follow/state` DONE → SUCCEEDED / NOT_FOUND·LOST·ARM_BUSY → FAILED |
| `confirm` ("됐어", 바로) | 기다리는 중·멈춤이면 `/mission/request confirm`, 아니면 `/arm/done` | 바로 SUCCEEDED |
| `cancel` (target_task_id) | "멈춰"와 같음: 바퀴 잠금, 다가가기 끔, `/arm/stop`, 임무 취소 | 취소 명령 = SUCCEEDED, 대상 = CANCELED |
| `go_area` (area) | **아직 없음** (정밀 도킹 개발 중, D87) | REJECTED |

규칙 (팀 README 와 같음): 다른 module_id 는 무시, task_id 없으면 REJECTED, 같은 task_id 는 한 번만, 모르는 type 은 REJECTED.
모바일은 한 번에 하나 → 하는 중에 온 작업은 REJECTED (main_service 가 하나씩 보냄). `/mobile/state` 는 1초마다 + 바뀔 때
(IDLE / RUNNING / WAITING = 사람이 가져가길 기다림 / PAUSED = 멈춘 공구 정리 기다림 / ERROR = 팔 오류·연결 안 됨).

- 판단: `link_core` (ROS 없음) + `test/test_link_core.cpp` (팀 규칙·command_node 와 같은 동작을 표로)
- 켜기: `robot link:=true` (기본 끔 — 서버·domain_bridge 가 모일 때). 토픽은 `module_id` 파라미터로 `/mobile/...`
- 빌드에 `factory_interfaces` 필요 (팀 저장소 `ros_ws/src/factory_interfaces`)
- 아직: `/mobile/slots` (위 카메라 칸 확인), `/mobile/pose`, `go_area` 도킹

## go_area (12-16)
- `TaskCommand{type:"go_area", area:"assembly"}` → `go_area` 프로그램(mobile_robot_navigation)을 자식으로 돌림:
  ACCEPTED → RUNNING 경로·이동·도착·도킹 → **SUCCEEDED = 도킹 완료** (종료 코드 0) / FAILED (마지막 ⛔ 줄) / 취소 = 바퀴 잠금 + 자식 Ctrl+C → CANCELED.
- 되는 자리: 파라미터 `go_areas` (기본 `[assembly, workspace]` — workspace 는 도킹 없이 Nav2 도착 = SUCCEEDED, 오픈암 도킹이 되면 `openarm` 추가). 그 밖 → REJECTED.
- 팔이 제자리가 아니면(받치는 중·움직이는 중·멈춤·오류) REJECTED. 임무 중이면 REJECTED.
- 먼저 켤 것: navigation.launch (`cmd_vel_out:=/cmd_vel_nav`), docking.launch (`mux:=true`), RViz 에서 위치 찍기.
- 혼자 켜기: `ros2 run mobile_robot_link link_node` · 손으로 명령 보내 보기는 README 아래 `ros2 topic pub` 예.

```
ros2 topic pub --once /mobile/task/command factory_interfaces/msg/TaskCommand "{task_id: 'test-1', job_id: 'G1', module_id: 'mobile', type: 'go_area', area: 'assembly'}"
ros2 topic echo /mobile/task/event
```
