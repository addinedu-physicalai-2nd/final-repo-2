# 12-17 밤 인계 (D150, 커밋 전)
## 바꾼 것 (노트북 파일)
- nav2_params_vic1.yaml = GitHub D125 판 + footprint 실측 [[0.12,±0.29],[-0.52,±0.29]] (폭54, 바퀴축 앞10·뒤50 +2cm) + global obstacle_layer 뺌 + global cost_scaling 5.0
- areas.yaml: door1(-2.08,-0.11) door2(-2.08,-7.0) door3(-2.08,-7.85, 작업장 문 정면) door4(-0.70,-7.85, 방 안)
  routes: ws>asm·ws>oa [door4,door3,door1] / asm>ws·oa>ws [door1,door3,door4] / home>asm [door2,door1] / home>ws [door3,door4]
- test_go_area.cpp: 몸 HALF_L .32 HALF_W .29 BACK .20, 루트 기대값 갱신 (아직 colcon test 안 돌림)
## 알게 된 것
- 막힘 원인: footprint 커서(0.30) 통로 여유 6cm + global 실시간 층. 박음 원인: D125의 ObstacleFootprint·transform_tolerance 2.0 빠졌던 것
- 도킹 상태(테이블 앞)에선 Nav2 goal 안 움직임(후진 금지) → ga 는 언도킹 먼저라 괜찮음
- ga <자리> true = 도킹 안 함 (정상)
## 다음
1. 실기: ga workspace true (문 정면 돌고 곧게 들어가나), 5개 루트, colcon test → 커밋·D150 기록
2. 근본: Smac Hybrid-A* + RPP/MPPI (치우친 축 사각 로봇, 좁은 문) — 큰 작업, 브리핑 먼저
## 규칙 + 시작 프롬프트
처음 사용자 프롬프트 그대로 따름 (한국어 존댓말·짧게, 큰 작업 브리핑 먼저, 하드웨어 안전, C++, venv 빌드 --symlink-install 금지,
명령은 블록마다 하나·터미널 번호는 블록 밖·매번 전부, 터미널 1 bringup(ssh vic1→bu) 2 navigation.launch.xml rviz:=true 3 mobile_robot_docking docking.launch.xml 4 실행,
켜기 1→3→2→4 끄기 4→2→3→1, 커밋 git -c user.name=JunYeoby -c user.email=leeswallow7277@icloud.com (AI 공동작성 금지), push 허락 시만, 토큰 요청 금지, 원인은 로그로, 토큰 최소).
시작: "docs/HANDOFF_1217_night.md 읽고 짧게 브리핑만 해."

## 20:08 사용자 결론 (최우선)
- 안 움직인 진짜 원인 = Nav2 파라미터(nav2_params_vic1.yaml). 도킹 상태 탓 아님으로 사용자가 확인.
- 다음 세션 1순위: 우리 맵(map_1217_clean, 통로 0.72 m·작업장 문 0.75 m)과 빅핑키 실측(폭 54, 축 앞 10·뒤 50)에 맞게 실무식으로 Nav2 파라미터 다시 잡기.
  볼 것: controller_server 로그(Failed to make progress·No valid trajectories), DWB critic 가중치·sim_time·min_speed, progress_checker, footprint 여유, local inflation, 
  필요하면 Smac Hybrid-A* + RPP/MPPI. 바꾸기 전에 브리핑.

## 20:41 최신 (토큰 소진 직전)
- nav2_params_vic1.yaml = 제조사 기본값 + goal checker xy 0.10·yaw 0.05, DWB xy 0.10 (오픈암 대기 자리 정확도). door2~4 는 areas.yaml 에 있음.
- 맵 map_1217_clean push 완료.
- ga openarm: Nav2 도착·길 붙기 OK(옆 -0.1 cm). 그런데 L1 에서 openarm_dock 이 0.25 m/s 명령을 내는데 자세가 37초 그대로 (dock_snaps/openarm_dock_1217_204016.log 의 path 줄)
  → 바퀴 명령이 안 먹음. 의심: /cmd_vel 경쟁(velocity_smoother 가 0 을 냄?)·토픽 이름·잠금. 도킹 중 `ros2 topic info /cmd_vel -v` 와 `ros2 topic echo /cmd_vel` 로 확인부터.
