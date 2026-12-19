# mobile_robot_navigation — 팀 맵 + Nav2 (vic1, 도메인 53)

팀원이 vic2 로 만든 맵·Nav2 수정본(12-15, `vic2_nav_share`)을 vic1 에 맞춘 패키지. 원본 묶음은 **도메인 60** — 우리는 **53** (50 서버·51 오픈암·52 조립·53 모바일).

| 파일 | 내용 |
|---|---|
| `maps/map_1217_clean.pgm`·`.yaml` | 팀 맵 (12-17 새 맵, 236×325칸, 5 cm/칸, origin (−3.557, −11.835)). 예전 finalproject_map 은 지움 |
| `params/nav2_params_vic1.yaml` | 빅핑키 제조사 `vicpinky_navigation/params/nav2_params.yaml` 전체 + 팀원이 바꾼 3가지 (아래) |
| `config/areas.yaml` | go_area 자리 (assembly·openarm·workspace + 경유점은 필요할 때). **12-17 새 맵이라 좌표는 save_area 로 다시 저장** (좌표 없는 줄 = go_area 가 거절) |
| `config/docks.yaml` | 도킹 표: 자리의 dock 이름 → 실행 파일·인자 (assembly = dock_assembly, openarm = openarm_dock + motion.yaml, 빠질 때 인자) |
| `config/openarm_route.txt` | 오픈암 가르친 길 (v12, 12-17 저장소로). 만들기 `build_openarm_route` 가 여기에 씀 → 빌드하면 openarm_dock 이 읽음 |
| `launch/navigation.launch.xml` | Nav2 노드를 직접 켬 (팀 맵·이 설정 기본). 제조사 bringup_launch 는 안 씀 — 기본(composition)은 velocity_smoother 가 빠져 있고, 다른 쪽은 수명 관리자 이름이 겹침 |

설정 파일은 저장소에 그대로 둠 (실무 방식: 로봇별 설정 파일을 패키지에 넣고 launch 기본값으로, 실행할 때 만들지 않음 — D125).
**12-17: 제조사 원본 그대로** (예전에 바꾼 6가지 — 팀원 `ObstacleFootprint`·도착 오차 0.10, 속도 0.225·가감속, amcl 2.0 — 모두 되돌림).
`ObstacleFootprint`(몸 사각형 전체 충돌 검사)로 한쪽 여유 5 cm 문에서 길이 막혔음 (D150). `tests/test_navigation_params.py` 가 원본과 같은지 확인.

바퀴 명령: controller·behavior → `/cmd_vel_nav_raw` → velocity_smoother → `cmd_vel_out` (기본 `/cmd_vel`).
바퀴 중재(twist_mux: docking.launch `mux:=true` 또는 robot)와 같이 켤 땐 `cmd_vel_out:=/cmd_vel_nav` (우선 10, 팔 작업·"멈춰" 잠금에 막힘).

로봇 크기(60×70 cm)·inflation 은 그대로 — 문 폭 약 78 cm, 한쪽 여유 약 9 cm.
도착 오차 10 cm 는 도킹 시작점 오차로 충분 (12-15 실기: 시작점 옆 4~10 cm 어긋나도 천장 마커로 다시 잡음).
제조사 원본이 바뀌면 이 파일도 같은 3가지로 다시 만듦.

## 도메인 53 (처음 한 번)
`~/.bashrc` 에 `export ROS_DOMAIN_ID=53` (노트북·빅핑키 둘 다). 새 터미널에서 `echo $ROS_DOMAIN_ID` → 53.
다르면 토픽 이름만 보이거나 `Frame [map] does not exist` (팀원 묶음은 60 이었음).

## 실행
- 빅핑키: `ros2 launch vicpinky_bringup bringup.launch.xml`
- Nav2 (빈 터미널, SLAM·텔레옵 끈 상태): `ros2 launch mobile_robot_navigation navigation.launch.xml`
  (다른 설정·맵: `params_file:=…` `map:=…`, twist_mux 와 같이: `cmd_vel_out:=/cmd_vel_nav`)
- RViz: `ros2 launch vicpinky_navigation nav2_view.launch.xml` → 2D Pose Estimate → 라이다 점이 문틀과 겹치는지 → 비상정지 옆에 사람 두고 Nav2 Goal
- 확인: `ros2 param get /controller_server FollowPath.critics` 에 `ObstacleFootprint` 없음, `ros2 param get /controller_server FollowPath.max_vel_x` = 0.25 (제조사), `ros2 topic info /cmd_vel_nav -v` 발행자 = velocity_smoother 하나

알려진 문제 (팀원 기록): bringup `Failed to set velocity mode` → Ctrl+C 후 다시. 문 앞 정렬 좌표 명령이 한 번 ABORTED (원인 모름).
구역 이름은 main_service 와 같음: `assembly`·`openarm`(12-16 하나로)·`workspace`. 대기(충전) 자리는 팀원이 정하면 `home` 을 바꿈.

## go_area 액션 서버 (지금 자리 → 자리, 도킹 자리면 도킹까지) — 12-17 C++ (예전 파이썬 go_area, D125)
navigation.launch 가 `go_area_server` 를 같이 켬 (`go_area:=false` 로 끔). 액션 `/go_area` (`mobile_robot_interfaces/action/GoArea`):
```bash
ros2 action send_goal /go_area mobile_robot_interfaces/action/GoArea "{area: openarm}" --feedback        # Nav2 → 대기 자리 → openarm_dock
ros2 action send_goal /go_area mobile_robot_interfaces/action/GoArea "{area: assembly, skip_dock: true}"  # Nav2 만
```
Nav2 opennav_docking 의 DockRobot 과 같은 모양: [빠지기] → Nav2 대기 자리까지 → [도킹]. 판단 `go_area_core` (ROS 없음, `test/test_go_area.cpp`), 노드는 Nav2·자식만.
1. 도킹 상태 `~/.ros/mobile_dock_state` = `docked <자리>` / `undocked` / `unknown <자리>`. 도킹·언도킹 시작 때 unknown → 성공하면 docked·undocked.
   **unknown 이면 움직이지 않고 REJECTED** (칸에 반쯤 들어갔을 수 있음): 로봇을 칸 밖으로 옮긴 뒤 `rm ~/.ros/mobile_dock_state`.
2. 다른 자리에 도킹해 있으면 그 자리 도킹 노드를 빠지기 인자로 먼저 (docks.yaml `undock_args`: 조립대 `stop_at_start:=true`, 오픈암 `undock:=true` → 출구).
3. **정해 둔 길** (12-17, `areas.yaml` 의 `routes`: `"출발>도착": [경유점 순서]`): 출발 = 이번에 빠진 도킹의 origin (오픈암 칸 = `home`) 또는
   지금 자리에서 1.5 m 안 자리. 길이 있으면 그 순서로 `NavigateThroughPoses` (서지 않고 지나감) — 예: 작업장 → 오픈암 = 3 → 2 → 1 → 대기 자리
   (Nav2 가 오픈암 통로를 거슬러 가지 않게). 길이 없을 때만 아래처럼 고름. 터미널에 `🗺️ 출발 … : 정해 둔 길` 이 나옴.
   Nav2 planner 로 경로를 한 번 받아, 경로가 경유점(방향 없는 자리)에서 `via_radius`(1.5 m) 안으로 지나가면 그 점을 넣어 `NavigateThroughPoses`
   (경유점 `pass_radius` 0.3 m 안으로 다가가야 '지남', 설치된 기본 BT 에서 이 값만 바꿔 `~/.ros/go_area_through_poses.xml`). 아니면 `NavigateToPose`.
4. 도킹 자리면 docks.yaml 의 실행 파일을 자식으로 (종료 코드 0 = 성공). 서버가 죽어도 자식은 SIGINT 를 받아 바퀴 0 뒤 끝 (PR_SET_PDEATHSIG).
- 취소 = Nav2 목표 취소 + 도킹 자식 Ctrl+C → 둘 다 선 뒤에만 CANCELED. 하는 중에 온 목표는 거절.
- 팀 서버(link)·음성(command_node)이 이 액션을 부름. 도킹까지 할 땐 docking.launch `mux:=true` 와 같이, Nav2 는 `cmd_vel_out:=/cmd_vel_nav`.

## save_area (지금 로봇 자리를 go_area 자리로 저장) — D125, 12-17 C++
로봇을 그 자리에 두고 RViz 에서 위치가 맞는지 본 뒤 (필요하면 localize)
`ros2 run mobile_robot_navigation save_area --ros-args -p name:=openarm` → 2초 평균으로 저장소 `config/areas.yaml` 의 그 줄만 바꿈
(dock 등 다른 값·주석은 그대로, 재는 동안 5 cm 넘게 움직이면 저장 안 함, `-p back:=0.15` = 몸 방향 반대로 15 cm 뒤를 저장). 그 뒤 빌드.
저장한 자리는 gtest `RepoAreasOnFreeCellsAndClear` 가 맵의 빈 칸·몸 테두리 20 cm 여유를 검사함 (빌드 뒤 `colcon test`).

## localize (위치 다듬기) — D125, 12-17 C++
2D Pose Estimate 로 대충 찍은 뒤 `ros2 run mobile_robot_navigation localize` → 25 cm 뒤로(BackUp) → 제자리 한 바퀴(Spin) →
amcl 흔들림(±cm·±°) 전후와 고친 양을 보여 줌. amcl 은 움직여야 갱신돼서(0.25 m·0.2 rad) 서 있으면 안 모임. Nav2 behavior_server 동작이라 몸 테두리 충돌 검사 켜짐.

## 위치(amcl) 주의 — D126·D127
- 2D Pose Estimate 를 손으로 찍으면 Nav2 도착이 시작점에서 수십 cm·약 10° 틀어짐 (12-16 실기). 도킹이 천장으로 '먼저 시작점으로' 메움 (D127).
- `localize`(돌며 모으기)는 12-16 실기에서 돌수록 흔들림이 커짐 (±33 → ±41 cm) → amcl 이 라이다로 못 고치는 상태 (원인 미확정: 맵·스캔 버림). 할 일.
- 바퀴 거리 수정 (hardware/vic1/README.md) 뒤 회전은 실제와 같음.

## 지운 것 (12-17)
예전 오픈암 가르치기 `openarm_teach`·`teach_core`·`repeat_core`, 조사 주행 `survey_snaps`·`drive_route`·`routes.yaml` (오픈암 정밀 도킹 D132~ 이 대신함), 파이썬 `go_area`·`save_area`·`localize`·`marker_watch` (C++ 로).
