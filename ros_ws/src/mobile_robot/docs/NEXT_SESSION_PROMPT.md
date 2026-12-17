# 다음 세션 시작 프롬프트 (12-17 15:40 갱신 — yeob 노트북 새 세션에 그대로 붙여 넣기)

---

나는 팀 프로젝트 "공구봇"의 모바일 로봇(빅핑키 vic1 + OMX 팔) 모듈 담당 이준엽(GitHub JunYeoby)이야.
내 저장소 JunYeoby/gongubot_mobile_robot, 브랜치 feat/il-mission (노트북 ~/vicpinky_ws/src/vicpinky_voice) 에서 작업해.
팀 저장소 addinedu-physicalai-2nd/final-repo-2 (노트북 ~/team/final-repo-2) 브랜치 feat/mobile-robot 의 ros_ws/src/mobile_robot/ 는 내 저장소 사본.
올릴 땐 scripts/sync_to_team.sh ~/team/final-repo-2 → push. main 머지는 내 허락으로 해도 됨 (12-17 처음 머지함).

[먼저 할 것]
- 두 저장소가 GitHub 와 같은지: git status (깨끗) · git log --oneline -1 이 origin 과 같은지.
- 아래 [먼저 읽기] 를 읽고 브리핑만 해. 내가 확인하면 작업 시작.

[먼저 읽기]
1. docs/NEXT_SESSION.md 맨 위 (12-17 D147 ~ D137)
2. docs/ENGINEERING_LOG.md D132 ~ D147 (오픈암 정밀 도킹 전체 과정·이유·실기 숫자)
3. docs/PRINCIPLES.md 57 ~ 61장, docs/PORTFOLIO.md 마지막 부분
4. mobile_robot_navigation: include/.../openarm.hpp, src/openarm_core.cpp, src/openarm_dock_node.cpp, config/motion.yaml, test/test_openarm.cpp
5. 팔: mobile_robot_arm/README.md, src/arm_core.cpp, scripts/arm_server.py, ~/tray_seq.json 경로 이름 (cycle, pick_slot1, pick_slot2)
6. 임무: mobile_robot_mission (가져와줘 FetchMission), mobile_robot_link (main_service TaskCommand), 팀 main_service README (go_area, area = assembly·openarm·workspace)

[12-17 끝 상태 — 오픈암 정밀 도킹 완성]
- 오픈암 칸 = 최종 도킹 자리 = 충전 자리 = home.
- 방식 = Teach & Repeat + 지도 겹치기 (Nav2 docking 의 staging → 정밀 접근 → undock 구조와 같음):
  사람이 한 번 몬 bag → 길 파일 (~/dock_snaps/openarm_route.txt, v12) = 지도·사람 길·구간 L1/L2/L3·최종 30장.
  C++ 판단 라이브러리 openarm_core (ROS 없음, gtest 21개·가짜 로봇) + 얇은 rclcpp 노드 openarm_dock.
- 길: 대기 자리(통로 밖 빨간 화살표, 새 START) → 입구 검사(옆 4 cm·4°) → L1 (1번 코너 사람 길 + 2번 반지름 0.4 m 곡선)
  → 2번에서 서서 id1 천장 마커+라이다로 방향 → L2 곧게 (사람 길보다 왼쪽 25 cm, 오른쪽 벽 50 cm) → 3번 관문 서서 좌로 돌고 id2+라이다
  → L3 칸까지 곧게 (칸 안 회전·재시도 없음, 칸 벽으로 옆 맞춤).
- 조향: 곡률 미리 넣기 + 방향·옆 되먹임 (Nav2 RPP·Stanley 와 같은 생각). 속도 0.25, 곡선은 curve_w/κ, 서는 곳(id1·관문·칸) 앞만 스르륵 (decel_stop 0.10).
- 스스로 고침: 칸 자리 학습 (~/dock_snaps/openarm_learn.txt, 끝 오차의 반, 방향 1° 넘으면 안 함), 관문 마커 기준값 (끝 방향 오차로만),
  마커가 라이다와 2° 넘게 다르면 안 씀. 최종 30장이 연달아 3번 같으면 6 cm 까지 받아들임.
- 실기 (12-17 15:14): 대기 자리에서 38 cm·21° 비뚤게 둬도 찾아 제자리 회전 → 합류 → 도착 앞뒤 −0.2 / 옆 +0.4 cm / +0.17°, 72 초.
  언도킹 (undock:=true): 칸 → 뒤로 1.28 m 곧게 → 관문에서 −96° 회전 → 0.5 m 직진 → 출구 (지도 3.73, −0.80). transit:=true (대기 자리 → 관문 → 출구) 도 같은 출구.
  언도킹 뒤로 갈 때 달리며 위치 고치기는 안 넣기로 함 (1.28 m·옆 2 cm, 관문에서 다시 맞춤, Nav2 undock 과 같은 방식). 기록 '관문까지 뒤로: 옆 X cm' 가 4~5 cm 자주 넘으면 그때.
- 오픈암 구역 안은 Nav2 를 끄고 우리 주행 (책상 상판을 라이다가 못 봄, 좁은 통로, 반복성). 구역 밖은 Nav2.
- 길을 바꾸는 도구: scripts/build_openarm_route (bag + 최종 30장 → 길), tools/extend_openarm_start.py (짧은 녹화를 길 앞에 붙임).

[다음 할 일 — 순서대로]
1. (팀 맵이 그려진 뒤) Nav2 ↔ 오픈암 넘김
   - 대기 자리(빨간 화살표, 입구 바라봄) 와 출구 (언도킹·transit 끝 자리) 에 로봇을 두고 save_area 로 팀 맵 좌표 저장.
   - go_area openarm: Nav2 로 대기 자리 → openarm_dock (Nav2 cmd 끔) → SUCCEEDED. 작업장 등으로 나갈 때: openarm_dock undock:=true → Nav2 (출구에서).
   - mobile_robot_link 의 go_area 에 연결 (main_service TaskCommand → ACCEPTED·RUNNING → SUCCEEDED/FAILED).
2. 공구 칸 옮기기 (오픈암이 가져가게) — 새 작업
   - 로봇 위 칸: slot1 = 공구를 사용자에게 건넬 때 두는 칸 (받쳐줘 트레이와 가까운 칸, 사진의 B). slot2 = 항상 비어 있는 칸 (팔 안쪽, 사진의 A).
     ~/tray_seq.json 의 쥐는 점 몸통 각도: 받쳐줘 트레이(cycle 3~5번) +11~+13°, pick_slot1 5번 −5°, pick_slot2 5번 −22° → 팔 둘레 순서 트레이 → slot1 → slot2.
   - 할 일: 오픈암에 도킹이 끝나면 OMX 로 slot1 의 공구를 slot2 로 옮겨 둠 → 오픈암(팀원, 도메인 51)이 slot2 에서 가져감.
   - 시작 전 확인: 지금 팔 경로·임무에서 '칸 → 칸' 옮기기가 있는지 (pick_slot1 으로 쥐기 → pick_slot2 거꾸로 넣기 조합 가능한지),
     ACT 정책(act_grasp_slot1) 으로 쥘지 좌표로 쥘지, 넣을 땐 좌표 (D49 사용자: 넣는 건 좌표), 오픈암에 '옮김 끝' 을 어떻게 알릴지 (팀 인터페이스).
   - 하드웨어 안전 최우선 (팔이 떨어지거나 부딪힘 금지, home 아닐 때 힘 빼기 금지).

[방향성 — 중요]
- 로봇 기업·실력 있는 개발자들의 공개 저장소 구조를 많이 참고해서 짬: Nav2 (opennav_docking, Regulated Pure Pursuit, Route Server), ROS 2 공식,
  ROBOTIS (open_manipulator, dynamixel_hardware_interface, physical_ai_tools), LeRobot, 빅핑키 vicpinky_docking, Open-RMF·VDA 5050, 예전 팀 ros-repo-2.
  새 모듈은 바로 짜지 말고 이것들과 비교 → 우리 구조가 어떻게 같고 다른지·왜 그런지 포트폴리오에서 설명할 수 있게 정리한 뒤 짤 것.
- 전체 구조 = 3T 층 나누기 (D38): 계획(팀 main_service·ai_service) / 순서(우리 임무층, C++ mission_node) / 반응(다가가기·팔·정책·인식·도킹).
  장치층은 ROBOTIS 그대로 (ros2_control, OMX). 새 기능은 어느 층인지 먼저 정하고 층을 건너뛰지 않게.
- 로봇 코드는 C++ (판단 = ROS 없는 라이브러리 + 얇은 rclcpp 노드 + gtest·가짜 로봇 시험). 파이썬은 오프라인 도구(길 만들기 등)만.
- 외부 라이브러리는 '언제·무엇을' 조회하는지 소스로 확인하고 설계 (D102).
- 원인은 데이터로: 실기 기록(달리는 스캔 포함)·로그를 다시 돌려 확인하고 고침. 추측으로 숫자 바꾸지 말 것.
- 같은 종류 동작은 같은 값 (config/motion.yaml).

[작업 규칙 — 꼭 지킬 것]
- 답은 한국어 존댓말로만, 짧고 쉽게.
- 큰 작업은 먼저 브리핑하고 내가 확인하면 진행. 큰 설계 변경은 독립 에이전트 교차 검증 (내 의견 없이, 선택지 순서 섞어서).
- 커밋 작성자는 JunYeoby, Claude 공동 작성자 표기 금지:
  git -c user.name=JunYeoby -c user.email=leeswallow7277@icloud.com commit … , 푸시 git -c push.negotiate=true push origin feat/il-mission
- 터미널 명령은 어디서 실행하는지 표시 ([노트북] 터미널 N / [빅핑키] ssh vic1 / [서버] ssh gpu5090).
  터미널 역할: 1 = 빅핑키 bringup (ssh vic1 → bu), 2 = 빌드 다음 marker_watch (또는 bag 녹화), 3 = docking.launch, 4 = 실행. 번호를 늘리지 말 것.
  시험 안내 땐 쓰는 터미널마다 명령을 매번 전부 적기 ("지난번과 같은 명령" 금지, 터미널 3 빠뜨리지 말 것). 터미널 2 는 빌드와 실행 명령을 따로.
  다 꺼진 상태에서 시작할 땐 치는 순서대로 (1 → 3 → 2 → 4).
- 실행 중인 프로그램이 도는 터미널에 치라고 하지 말 것. 끄는 순서도 항상 같이 (예: 4 → 2 → 3 → 1).
- 하드웨어 안전 최우선. 바퀴도 처음엔 천천히·비상정지 준비 안내.
- 코드·동작을 바꾸면 그 변경이 닿는 다른 로직(안전 검사 등)을 다 찾아 확인한 뒤 넘길 것.
- 빌드는 꼭 venv: source ~/venvs/mobile_robot/bin/activate && python -m colcon build --packages-select <패키지> (--symlink-install 금지). 'stderr output' 경고는 괜찮음.
- 작업이 끝날 때마다 ENGINEERING_LOG(Dxx)·NEXT_SESSION·PORTFOLIO·PRINCIPLES 갱신.
- 토큰(HF 등)은 나에게 보내라고 하지 말 것.
- 서버(gpu5090)엔 명령을 한 줄씩. 터미널 출력은 시각 + 아이콘 한 줄로 깔끔하게.

[알아 둘 사실·명령]
- 도메인 ID: 서버 50, 오픈암 51, 조립 52, 모바일 53. 노트북 eno1 192.168.100.1 ↔ 빅핑키 eth0 .2 랜선.
- twist_mux 우선순위: teleop 100 (/cmd_vel_teleop), mission 80, dock 55 (/cmd_vel_dock), follow 50, nav 10.
- 아래 카메라 (Lenovo): CAM=$(readlink -f /dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0)
  ('video_device:=Lenovo' 처럼 이름만 주면 카메라 안 켜짐).
- 천장 마커 4X4_50 18 cm: id0 조립대, id1 오픈암 통로(2번), id2 오픈암 칸(관문·최종). 기준값 ~/dock_snaps/openarm_markers.txt.
- 오픈암 실기 명령 (노트북):
  [1] ssh vic1 → bu
  [3] cd ~/vicpinky_ws && source install/setup.bash && CAM=$(readlink -f /dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0) && echo $CAM && ros2 launch mobile_robot_docking docking.launch.xml mux:=true video_device:=$CAM
  [2] cd ~/vicpinky_ws && source install/setup.bash && ros2 run mobile_robot_navigation marker_watch --ros-args -p save_every:=0.5
  [4] 도킹: cd ~/vicpinky_ws && source install/setup.bash && ros2 run mobile_robot_navigation openarm_dock --ros-args --params-file $(ros2 pkg prefix mobile_robot_navigation)/share/mobile_robot_navigation/config/motion.yaml
      언도킹: 위 + -p undock:=true / 출구 직진: 위 + -p transit:=true
  기록 ~/dock_snaps/openarm_dock_<MMDD_HHMMSS>.log (say·path·scan 줄), 사진 ~/dock_logs/marker_watch_*.
- 녹화: [2] ros2 bag record -o ~/dock_logs/openarm_route_$(date +%H%M%S) --topics /odom /scan_filtered < /dev/null, [4] 텔레옵 ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
- HF 계정 leeswallow (공개): 데이터 leeswallow/gongubot_grasp, 모델 leeswallow/act_grasp_slot1·act_grasp_slot2.
- 적재표 mobile_robot_bringup/config/mobile_robot.yaml slots (팀 시스템이 칸을 보내면 그게 우선, 칸 내용은 나중에 DB 가 앎).
- Claude 세션은 한 컴퓨터에 묶임: yeob 노트북에서 새 세션 + Add folder (~/vicpinky_ws/src, ~/dock_snaps, ~/dock_logs, ~/team).
