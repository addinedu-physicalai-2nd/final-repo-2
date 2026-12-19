# 12-18 아침 시작 (D151: 작업장 문 통과 — B 문 통과(door_transit) 먼저, A Smac+RPP 비교)

시작 프롬프트: "docs/HANDOFF_1218_morning.md 읽고 짧게 브리핑만 해." (원인·결정: ENGINEERING_LOG D150·D151)

## 밤사이 한 것 (노트북 파일만, git 커밋 안 함)
- **원인 (오프라인 검사, tools/route_feasibility.py)**: 몸이 바퀴 축 앞 0.12·뒤 0.52 m 라 제자리 회전 지름 1.2 m > 문 0.75·통로 0.72.
  우리 맵·몸(+3 cm)으로 Smac Hybrid 흉내: 앞으로만 + 회전 반경 0.35 → 문 길 6개 실패 / 0.20 → 정해 둔 길 8개 모두 됨.
- **1순위 `nav:=smac`** (`params/nav2_params_smac.yaml`): 경로 Smac Hybrid-A* (몸 사각형 검사, 반경 0.20, 앞으로만) + 따라가기 RPP (0.20 m/s, 제자리 회전·후진 끔).
  독립 에이전트 교차 검증도 같은 선택. 파라미터 이름은 Nav2 Jazzy 소스와 대조, 두 플러그인 노트북에 설치돼 있음.
- **차선책 `door_transit:=true`** (go_area): 작업장 문(door3↔door4)만 Nav2 대신 — Nav2 로 문 앞까지 (문 쪽을 보고 섬) →
  맵으로 '돌고 곧게 가는 동안 몸 여유 ≥ 2 cm' 미리 보기 (모자라면 들어가지 않고 멈춤) → 직선 따라 곧게 (0.08 m/s, 라이다로 앞 25 cm 막힘 보면 섬).
- **문 경유점 옮김 (두 방법 모두)**: door3 (-2.00, -7.82), door4 (0.60, -7.95). 둘 다 몸이 제자리에서 다 돌 수 있고, 둘 사이 곧은 줄 여유 4 cm (gtest 로 확인).
- 검사 (Claude 작업 공간, ROS 없음): gtest 26 · pytest 299 통과. go_area_server.cpp 는 빌드 못 해서 독립 에이전트가 API 대조 리뷰 (문제 없음).
- 둘 다 빼고 켜면 (`nav:=vic1`, door_transit 끔 = 기본) 어제 저녁 설정 그대로.

## 23:50 추가 검사 (바퀴 모델 시뮬레이션) → **시험 순서를 B(차선책) 먼저로 바꿈**
- B 문 통과: Nav2 가 문 앞에 ±10 cm·±10° 어긋나게 서도 실제 제어 궤적으로 문틀 여유 ≥ 3.3 cm, 끝 오차 < 2 cm (두 방향, gtest 로 고정).
  문 통과 전 미리 보기도 '곧은 줄' 대신 이 궤적으로 바꿈 (곧은 줄로 보면 75번 중 60번 괜히 멈췄음).
- 오픈암 마지막 접근도 같은 시뮬레이션: pre 에 오른쪽 10 cm 로 서면 엉덩이가 벽에 닿는 경우가 있어 → 제어 고침(20° 넘게 틀어지면 제자리에서 먼저 돎,
  직선과 이루는 각 ±0.7 rad 까지) + openarm_pre 를 9 cm 왼쪽 (2.250, -0.530) → ±10~15 cm·0~-60° 도착에서 여유 ≥ 10 cm, 끝 오차 < 5 cm.
- A (Smac + RPP) 시뮬레이션: 통로 → 작업장 방향은 됨 (단 door3→door4 문틀 여유 0.6 cm 로 빠듯).
  **작업장 → 통로 방향은 door3 에서 북쪽으로 꺾을 때 전진만으로 작은 원을 그리며 벽에 닿음 (-4 cm)**. 앞만 가는 길(DUBIN)의 한계.
  → A 는 작업장에서 나가는 길(작업장→조립대·오픈암)에서 실패할 가능성이 큼. B 는 문 앞(door3)에서 DWB 가 제자리로 돎 (그 자리는 다 돌 수 있음, 여유 4 cm).
- 그래서 **B 먼저 (nav:=vic1 + door_transit:=true)**, A 는 시간 될 때 통로→작업장 한 방향만 비교로.

## 00:00 추가
- **Nav2 복구에서 제자리 돌기(1.57 rad)·뒤로 가기(0.30 m) 뺌** (기본 BT 의 RoundRobin). 남는 복구 = 지도 지우기·5초 기다리기 → 다시 계획.
  go_area 가 노트북 /opt 의 Nav2 BT 를 고쳐 ~/.ros/go_area_*.xml 로 씀 (노트북 실제 파일로 gtest 확인). 켤 때 터미널 2 에 `🌳 Nav2 복구: 지도 지우기·기다리기만`.
  되돌리기: go_area_server 파라미터 motion_recovery:=true.
- **켤 때 위치 자동**: 상태 파일이 `docked openarm` 이면 amcl 이 켜진 뒤 home (2.752, -4.626, 1.0°) 로 /initialpose (터미널 2 `📍 켤 때 위치: … home …`).
  home = 22:01 오픈암 도킹 끝난 자리 (사용자: 마커로도 맞음). 아니면 지금처럼 원점·2D Pose Estimate. 상태 파일이 틀리면(로봇을 손으로 옮김) 위치도 틀림 → 2D Pose Estimate.
- gtest 31 (켤 때 위치·BT 고치기 포함).

## 00:10 추가 — 모바일 현장 화면 `mobile_robot_hmi` (D152, 새 패키지)
- main_service 관제·조립 셀 현장 화면과 같은 틀 (C++ httplib, 같은 팔레트). http://<노트북>:8090
- 지도(자리·문·정해 둔 길·몸 사각형), 지금 일(자리 이동 단계), 명령(이동·공구·팔·사람), 손 카메라, 로그, 알람.
- 명령은 TaskCommand → mobile_robot_link (팀 서버와 같은 길). link 꺼져 있으면 알람. robot.launch(hmi:=true 기본)·team.launch 가 켬.
- 빌드: `python -m colcon build --packages-select mobile_robot_hmi mobile_robot_bringup` → `colcon test --packages-select mobile_robot_hmi`
- 혼자 띄워 보기: `ros2 run mobile_robot_hmi hmi_node` → 브라우저 http://localhost:8090 (로봇 없이도 지도·알람은 보임)
- 화면만 고칠 때: `python3 src/vicpinky_voice/mobile_robot_hmi/tools/mock_server.py --scene door` (가짜 상태)

## 아침 순서 (다 끈 상태에서 1 → 3 → 2 → 4, 로봇은 원점)
터미널 2 — 브랜치 (처음 한 번)
```
cd ~/vicpinky_ws/src/vicpinky_voice && git checkout -b feat/nav-smac-rpp && git status --short
```
터미널 1
```
ssh vic1
```
```
bu
```
터미널 3 — `mux:=true` 꼭
```
cd ~/vicpinky_ws && source install/setup.bash && ros2 launch mobile_robot_docking docking.launch.xml mux:=true
```
터미널 2 — 빌드 (끝에 `Finished <<< mobile_robot_navigation`)
```
cd ~/vicpinky_ws && source ~/venvs/mobile_robot/bin/activate && python -m colcon build --packages-select mobile_robot_navigation
```
터미널 2 — 새 코드 확인 (`1` 이상)
```
grep -c "door_transit" ~/vicpinky_ws/install/mobile_robot_navigation/lib/mobile_robot_navigation/go_area_server
```
터미널 2 — 검사 (`0 failures`)
```
cd ~/vicpinky_ws && source install/setup.bash && colcon test --packages-select mobile_robot_navigation && colcon test-result --verbose
```

### 시험 B — 먼저 할 것 (vic1 + 문 통과)
터미널 2
```
cd ~/vicpinky_ws && source install/setup.bash && ros2 launch mobile_robot_navigation navigation.launch.xml cmd_vel_out:=/cmd_vel_nav rviz:=True door_transit:=true
```
터미널 4
```
echo undocked > ~/.ros/mobile_dock_state
```
```
gar workspace
```
✅ 터미널 2 에 `🚪 door3 → door4 문 통과 (여유 _ cm …)` 후 곧게 문을 지남. `⛔ … 문 통과 전 검사에서 멈춤` 이면 들어가지 않은 것 (그 줄을 Claude 에게).
`✋ 직선 접근: 앞이 막혀 기다림` 이 사람 없이 계속 나오면 라이다가 몸을 보는 것 → `ros2 param set /go_area_server front_stop 0.0` (끔) 은 Claude 와 상의 후.

### 시험 A — Smac + RPP (B 뒤에 비교로. 작업장→통로 방향은 실패 예상)
터미널 2
```
cd ~/vicpinky_ws && source install/setup.bash && ros2 launch mobile_robot_navigation navigation.launch.xml cmd_vel_out:=/cmd_vel_nav rviz:=True nav:=smac
```
✅ 켤 때 `Created global planner plugin GridBased of type nav2_smac_planner::SmacPlannerHybrid`,
`Created controller : FollowPath of type nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`

터미널 4
```
echo undocked > ~/.ros/mobile_dock_state
```
```
gar workspace
```
✅ 문을 지나 작업장 도착. 문 앞에서 멈추거나 어색하면 비상정지 → "봐" (기록 nav_dbg/)

### 둘 다 되면
동선 ① workspace ② `bash ~/vicpinky_ws/src/vicpinky_voice/nav_dbg/gar_home.sh` ③ assembly ④ workspace ⑤ assembly ⑥ gar_home.sh ⑦ workspace
→ ENGINEERING_LOG·NEXT_SESSION·PORTFOLIO·PRINCIPLES → 커밋 (JunYeoby) → 팀 동기화. nav_dbg 는 커밋하지 않음.

## 남은 위험
- A: RPP 가 앞을 보는 거리(0.20~0.40 m)만큼 모서리를 질러 문틀 가까이서 '충돌 감지' 로 설 수 있음 → lookahead 줄이기. 경로 계획 3초 넘으면 max_planning_time.
- B: 맵 미리 보기는 저장된 맵 기준 (문 옆에 새로 놓인 물건은 라이다 앞 막힘만 봄 — 몸 옆은 안 봄). 0.08 m/s 로 느림 (문 2.6 m ≈ 35초).
