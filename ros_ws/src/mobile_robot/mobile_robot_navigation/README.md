# mobile_robot_navigation — 팀 맵 + Nav2 (vic1, 도메인 53)

팀원이 vic2 로 만든 맵·Nav2 수정본(12-15, `vic2_nav_share`)을 vic1 에 맞춘 패키지. 원본 묶음은 **도메인 60** — 우리는 **53** (50 서버·51 오픈암·52 조립·53 모바일).

| 파일 | 내용 |
|---|---|
| `maps/finalproject_map.pgm`·`.yaml` | 팀 맵 (353×348칸, 5 cm/칸). 손으로 정리한 맵 — 막아 둔 경계 일부는 실제 벽이 아님(라이다에 안 보임), SLAM 원본과 ~5 cm 다를 수 있음 |
| `params/nav2_params_vic1.yaml` | 빅핑키 제조사 `vicpinky_navigation/params/nav2_params.yaml` 전체 + 팀원이 바꾼 3가지 (아래) |
| `config/areas.yaml` | go_area 자리 (assembly·openarm·workspace·home, 경유점 node5·node6). assembly = 도킹 시작점 15 cm 뒤 (천장 측정), openarm = 임시 (팀원 openarm_l 을 벽에서 띄운 값, 오픈암 도킹 뒤 save_area) |
| `launch/navigation.launch.xml` | Nav2 노드를 직접 켬 (팀 맵·이 설정 기본). 제조사 bringup_launch 는 안 씀 — 기본(composition)은 velocity_smoother 가 빠져 있고, 다른 쪽은 수명 관리자 이름이 겹침 |

설정 파일은 저장소에 그대로 둠 (실무 방식: 로봇별 설정 파일을 패키지에 넣고 launch 기본값으로, 실행할 때 만들지 않음 — D125).
원본과 다른 곳 (시험 `tests/test_navigation_params.py` 가 목록 밖 변경을 막음):
1. 팀원: `FollowPath.critics` 에 `ObstacleFootprint` + `ObstacleFootprint.scale: 0.02` (몸 테두리 전체로 충돌 검사), `xy_goal_tolerance` 0.25 → 0.10 m
2. 사용자 12-16: 최고 0.15(팀원) → **0.225 m/s** (1.5배)
3. 부드럽게: velocity_smoother 가속 0.3·감속 0.4 m/s²·회전 0.8 rad/s²·회전 최고 0.6, OPEN_LOOP. FollowPath 가속 한도도 같게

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
- 확인: `ros2 param get /controller_server FollowPath.critics` 에 `ObstacleFootprint`, `ros2 param get /controller_server FollowPath.max_vel_x` = 0.225, `ros2 topic info /cmd_vel -v` 발행자 = velocity_smoother 하나

알려진 문제 (팀원 기록): bringup `Failed to set velocity mode` → Ctrl+C 후 다시. 문 앞 정렬 좌표 명령이 한 번 ABORTED (원인 모름).
구역 이름은 main_service 와 같음: `assembly`·`openarm`(12-16 하나로)·`workspace`. 대기(충전) 자리는 팀원이 정하면 `home` 을 바꿈.

## go_area (지금 자리 → 자리, 도킹 자리면 도킹까지) — D125
```bash
ros2 run mobile_robot_navigation go_area --ros-args -p area:=assembly            # Nav2 → 도착 → dock_assembly (팔 없이)
ros2 run mobile_robot_navigation go_area --ros-args -p area:=workspace           # Nav2 만
ros2 run mobile_robot_navigation go_area --ros-args -p area:=assembly -p dock:=false
```
1. Nav2 planner 로 지금 자리 → 목적지 경로를 한 번 받음.
2. 경로가 경유점(`node5`·`node6`, 좁은 문·U턴 앞)에서 `via_radius`(1.5 m) 안으로 지나가면 경로 순서대로 그 점을 넣어
   `NavigateThroughPoses` (서지 않고 지나감). 경유점에 `pass_radius`(0.3 m) 안으로 다가가야 '지남' (Nav2 기본 BT 는 0.7 m 라
   모서리를 자를 수 있어, 설치된 기본 BT 에서 이 값만 바꿔 `~/.ros/go_area_through_poses.xml` 로 넘김). 아니면 `NavigateToPose`. 판단은 `route_core.py` (ROS 없음, `tests/test_navigation_route.py`).
3. `areas.yaml` 에 `dock` 이 있는 자리(지금 assembly)는 도착 뒤 `dock_<dock>` 를 실행, 그 결과(종료 코드)가 go_area 결과 (= 나중에 link 의 SUCCEEDED).
- 도킹까지 할 땐 docking.launch `mux:=true` 와 같이 → Nav2 는 `cmd_vel_out:=/cmd_vel_nav` (twist_mux 하나로 모음).
- Ctrl+C = Nav2 목표 취소, 도킹 중이면 도킹 노드가 바퀴 0 을 보내고 끝냄.

## save_area (지금 로봇 자리를 go_area 자리로 저장) — D125
로봇을 그 자리에 두고(assembly = 도킹을 시작할 자리, 테이블을 보는 방향), RViz 에서 위치가 맞는지 본 뒤
`ros2 run mobile_robot_navigation save_area --ros-args -p name:=assembly` → 2초 평균으로 `config/areas.yaml` 의 그 줄만 바꿈
(dock 등 다른 값·주석은 그대로, 재는 동안 5 cm 넘게 움직이면 저장 안 함). 그 뒤 빌드.

## localize (위치 다듬기) — D125
2D Pose Estimate 로 대충 찍은 뒤 `ros2 run mobile_robot_navigation localize` → 25 cm 뒤로(BackUp) → 제자리 한 바퀴(Spin) →
amcl 흔들림(±cm·±°) 전후와 고친 양을 보여 줌. amcl 은 움직여야 갱신돼서(0.25 m·0.2 rad) 서 있으면 안 모임. Nav2 behavior_server 동작이라 몸 테두리 충돌 검사 켜짐.

## 위치(amcl) 주의 — D126·D127
- 2D Pose Estimate 를 손으로 찍으면 Nav2 도착이 시작점에서 수십 cm·약 10° 틀어짐 (12-16 실기). 도킹이 천장으로 '먼저 시작점으로' 메움 (D127).
- `localize`(돌며 모으기)는 12-16 실기에서 돌수록 흔들림이 커짐 (±33 → ±41 cm) → amcl 이 라이다로 못 고치는 상태 (원인 미확정: 맵·스캔 버림). 할 일.
- 바퀴 거리 수정 (hardware/vic1/README.md) 뒤 회전은 실제와 같음.

## survey_snaps (조사 주행 기록) — 오픈암 도킹 자리 잡기 (12-16)
`ros2 run mobile_robot_navigation survey_snaps` → 10 cm·10° 움직일 때마다 아래 카메라 사진 + odom·map 자세(사진 찍은 시각) + 라이다 스캔 →
`~/dock_logs/survey_<시각>/` (NNN.jpg, index.jsonl, camera_info.json). 천장 마커 자리·간격, 라이다가 어느 벽을 보나를 분석할 때.
