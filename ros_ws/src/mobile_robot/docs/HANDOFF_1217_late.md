# 12-17 22:10 인계 (D150 이어서, 노트북 파일만 바뀜 · git 커밋 안 함)

## 시작 프롬프트
"docs/HANDOFF_1217_late.md 와 docs/HANDOFF_1217_night.md 읽고 짧게 브리핑만 해." (규칙은 night 파일 맨 아래와 같음)

## 실기 순서 (터미널)
1 = ssh vic1 → bu / 3 = `ros2 launch mobile_robot_docking docking.launch.xml mux:=true` (**mux:=true 꼭**: 없으면 twist_mux 가 없어 /cmd_vel 보내는 쪽 0 → 바퀴 안 움직임)
2 = 빌드 → `grep -c approach_max_w ~/vicpinky_ws/install/mobile_robot_navigation/lib/mobile_robot_navigation/go_area_server` (1 이상) → navigation.launch.xml cmd_vel_out:=/cmd_vel_nav rviz:=True (로봇은 원점에서 켬 = 2D Pose 안 찍음)
4 = `echo undocked > ~/.ros/mobile_dock_state` → `gar <자리> [true]` (nav_dbg/gar.sh: 실행 + 기록을 nav_dbg/<시각>_<자리>/ 에 자동 저장)

## 오늘 밤 바꾼 것
- nav2_params_vic1.yaml: footprint 실측 [[0.12,±0.29],[-0.52,±0.29]], DWB BaseObstacle→ObstacleFootprint, goal xy 0.10·yaw 0.15,
  controller transform_tolerance 1.0, amcl update_min 0.1/0.1, behavior spin 0.5 rad/s·acc 1.0, global costmap obstacle_layer 뺌
  (tests/test_navigation_params.py CHANGED 에 다 적음)
- areas.yaml: openarm 시작점 26 cm 앞 (2.356, -0.929), openarm_pre (2.343, -0.529) = 시작점 0.4 m 위 넓은 곳, home {goal: false} (아직 좌표 없음)
- go_area: pre 가 있으면 pre 까지 Nav2 (오던 방향 그대로 섬) → approach(): map 자리 20 Hz 로 보며 목적지 직선 따라 붙기 (최대 0.35 rad/s, /cmd_vel_nav_raw) → 🎯 도착 오차 출력
  (Nav2 spin 은 odom 만 봐서 26° 더 돌았음 — 쓰지 않음). 출발 = TF 자리에서 가장 가까운 저장 자리, 정해 둔 길이면 경로 계획 안 함
- 21:49~21:57 go_area_server.cpp 멤버 3줄 실수로 지워 빌드 실패 → 그동안 옛 코드로 돌았음. 22:00 고침
- nav_dbg/gar_home.sh: 오픈암 도킹 성공하면 save_area name:=home

## 실기 결과
- 22:00 `gar openarm true` + 언도킹·나오기까지 됨 (새 접근 코드)
- 22:02 home → workspace: 문 앞 (-0.49, -6.67)에서 door3 경로 4번 실패 → global obstacle_layer 뺌 (위)
- 22:08 `gar workspace`: (사용자 확인) 바퀴는 움직였고, home 쪽에서 작업장 가는 **문(door3 → door4)을 Nav2 가 못 지나감**. 기록: nav_dbg/220757_workspace
  해결 방향 (사용자와 다음 세션에 정함): 문 통과 구간도 오픈암처럼 '문 앞 정렬 → 문 축 직선 따라 통과' (go_area approach() 재사용,
  routes 에 문 구간 표시). 근본은 RPP/MPPI + Smac Hybrid-A* (큰 작업, 교차 검증·브리핑 먼저)

## 다음
1. 위 22:08 원인 → ① workspace ② gar_home.sh ③ assembly ④ workspace ⑤ assembly ⑥ gar_home.sh ⑦ workspace (5개 길 전부)
2. home 저장되면: docked openarm 상태로 켜면 home 좌표로 initialpose 자동 (코드 아직 없음)
3. gtest·pytest → 커밋 (JunYeoby) → 팀 저장소 동기화, ENGINEERING_LOG D150·NEXT_SESSION 갱신. nav_dbg 는 커밋하지 않음
4. 근본: MPPI/RPP + Smac Hybrid-A* (큰 작업, 교차 검증·브리핑 먼저)
