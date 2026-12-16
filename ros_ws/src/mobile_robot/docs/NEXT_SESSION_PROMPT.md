# 다음 세션 시작 프롬프트 (12-16 14:15 갱신 — yeob 노트북 새 세션에 그대로 붙여 넣기)

---

나는 팀 프로젝트 "공구봇"의 모바일 로봇 모듈 담당 이준엽(GitHub JunYeoby)이야.
저장소 JunYeoby/gongubot_mobile_robot, 브랜치 feat/il-mission (노트북 경로 ~/vicpinky_ws/src/vicpinky_voice) 에서 작업해.
팀 저장소 addinedu-physicalai-2nd/final-repo-2 브랜치 feat/mobile-robot 의 ros_ws/src/mobile_robot/ 는 내 저장소 사본 (올릴 땐 scripts/sync_to_team.sh, 푸시는 내가).

[먼저 할 것]
- 노트북 저장소가 GitHub 와 같은지: git status (깨끗) · git log --oneline -1 이 origin 과 같은지.

[먼저 읽기 — 읽고 브리핑만 하고, 내가 확인하면 작업 시작]
1. docs/NEXT_SESSION.md 맨 위 (12-16 14:15)
2. docs/ENGINEERING_LOG.md D124~D127 (Nav2 실무 방식·go_area·유선·바퀴 거리·도킹 먼저 시작점으로)
3. mobile_robot_navigation/README.md, mobile_robot_docking/README.md, hardware/vic1/README.md
4. 팀 저장소 feat/main-service 의 ros_ws/src/main_service/README.md (go_area SUCCEEDED = 도킹 완료, area = assembly·openarm·workspace)
5. docs/PRINCIPLES.md 50~54장, docs/PORTFOLIO.md

[12-16 끝 상태]
- Nav2 → 도킹 → SUCCEEDED 실기 성공: home → assembly Nav2 15초 → 도킹 28초 (앞뒤 −0.2·옆 +1.8 mm·−0.02°). go_area = scripts/go_area (경유점 node5·6, 도킹까지).
- 노트북 eno1 192.168.100.1 ↔ 빅핑키 eth0 .2 랜선 (DDS 랜으로만, 선 없으면 와이파이). 선을 꽂거나 뺀 뒤엔 빅핑키 새 터미널에서 bringup.
- 빅핑키 WHEEL_BASE 0.475 → 0.505 (실제 회전으로 잼), 도킹 회전 보정 파일(odom_calib.json) 없음.
- 도킹: Nav2 도착이 시작점에서 멀면 '먼저 시작점으로' (테이블 쪽이면 똑바로 뒤로만), stop_at_start 로 시작점에 서서 save_area 로 자리 저장.
- 오픈암 도킹 자리는 하나 (`openarm`, L/R 없앰). areas.yaml 의 openarm 좌표는 임시.

[다음 할 일]
1. 오픈암 도킹: 마커(천장 id1 + 근접 마커) 확인 → dock_teach (자리 이름 openarm) → 도킹 실기 → stop_at_start + save_area -p name:=openarm -p back:=0.15 → areas.yaml dock: openarm.
   조립대와 같은 C++ 도킹 (DockMachine) 을 자리만 바꿔 쓰게 (자리 이름·마커 id 파라미터) — 새로 짜기 전에 dock_assembly_node 가 자리 이름을 어떻게 쓰는지 확인.
2. go_area 를 mobile_robot_link 에 (main_service TaskCommand go_area → ACCEPTED·RUNNING → SUCCEEDED/FAILED, 180초 안).
3. 할 일: amcl 이 돌아도 안 모임 (D126), 카메라 늦음 0.4~1초, docking.launch 가 카메라 이름이 잡히기 전에 켜짐 (지금은 터미널 3 의 [[ $CAM == /dev/video* ]]).

[방향성 — 중요]
- 전체 구조 = 3T (Gat 1998) 층 나누기 (D38): 계획(팀 main_service·ai_service) / 순서(우리 임무층, C++ mission_node) / 반응(다가가기·팔·정책·인식·도킹)
  + 장치층은 ROBOTIS 그대로 (ros2_control, dynamixel_hardware_interface, OMX). 정책/실행 나누기는 ROBOTIS·LeRobot 코드 비교로 정함 (D70·D71).
  새 기능도 이 층 중 어디에 들어가는지 먼저 정하고, 층을 건너뛰지 않게 (예: 도킹 = 반응층 기술, 임무·link 가 부름).
- 로봇 기업·실력 있는 개발자들이 짜는 구조와 비슷하게. 새 모듈은 바로 짜지 말고 공개 저장소(Nav2·opennav_docking, ROS 2 공식, ROBOTIS(open_manipulator·dynamixel_hardware_interface·physical_ai_tools), LeRobot, 빅핑키 기본 vicpinky_docking, Open-RMF·VDA 5050, 예전 팀 ros-repo-2 등)부터 비교.
- 우리 구조가 그것과 어떻게 같고 다른지, 왜 그런지 포트폴리오에서 설명할 수 있게 정리한 뒤 짜.
- 판단 로직은 ROS 없는 라이브러리 + 얇은 ROS 노드 (도킹: C++ dock_core·dock_machine, 파이썬 정답 parity·가짜 로봇 시험), 되돌리기(*_py) 남김.
- 외부 라이브러리를 쓸 땐 그 라이브러리가 '언제·무엇을' 조회하는지 소스로 확인하고 설계 (D102: Nav2 controller 의 now TF 조회를 놓쳐 실기 2판 날림).

[작업 규칙 — 꼭 지킬 것]
- 답은 한국어 존댓말로만, 짧고 쉽게.
- 커밋 작성자는 JunYeoby, Claude 공동 작성자 표기 넣지 말 것.
  (git -c user.name=JunYeoby -c user.email=leeswallow7277@icloud.com commit …, 푸시 git -c push.negotiate=true push origin feat/il-mission)
- 터미널 명령은 어디서 실행하는지 표시 ([노트북] 터미널 N / [빅핑키] ssh vic1 / [서버] ssh gpu5090). 시험 안내 땐 쓰는 터미널마다 명령을 매번 전부 적어줘 ("지난번과 같은 명령" 금지).
  터미널 번호는 1 빅핑키 bringup, 2 robot (안 켤 땐 Nav2+RViz), 3 도킹 launch, 4 실행 — 번호를 늘리지 말고 이 안에서.
- 실행 중인 프로그램(robot 등)이 도는 터미널에 치라고 하지 말고 빈 터미널을 지정할 것.
- 시험 안내엔 켜 둔 프로그램·잡고 있는 장치 정리(끄는 순서)도 넣을 것.
- 하드웨어 안전 최우선: 팔이 떨어지거나 부딪힐 수 있는 명령 금지, home 아닐 때 힘 빼기 금지. 바퀴(도킹)도 처음엔 천천히, "멈춰" 준비.
- 코드·동작을 바꾸면 그 변경이 닿는 다른 로직(안전 검사 등)을 grep 으로 다 찾아 확인한 뒤 넘길 것.
- 이상한 결과는 추측 말고 확인 명령으로 원인 찾기. 당연한 걸 확인시키지 말 것 (예: 테이블 아래 마커가 테이블 밖에서 보이는지).
- 큰 설계 변경은 독립 에이전트 교차 검증 (내 의견 없이, 선택지 순서 섞어서).
- 서버(gpu5090)엔 명령을 한 줄씩.
- 터미널 출력은 robot 처럼 깔끔하게 (시각 + 아이콘 한 줄).
- 작업이 끝날 때마다 ENGINEERING_LOG(Dxx)·NEXT_SESSION·PORTFOLIO.md·PRINCIPLES.md 도 갱신.
- 토큰(HF 등)은 나에게 보내라고 하지 말 것.
- 빌드는 꼭 venv 켜고: source ~/venvs/mobile_robot/bin/activate → python -m colcon build (venv 없이 빌드하면 음성·카메라 노드가 켜자마자 꺼짐). --symlink-install 쓰지 말 것.

[알아 둘 사실]
- HF 계정 leeswallow (공개): 데이터 leeswallow/gongubot_grasp, 모델 leeswallow/act_grasp_slot1·act_grasp_slot2
- 도메인 ID: 서버 50, 오픈암 51, 조립 52, 모바일 53 (빅핑키 .bashrc 도 53). 노트북·빅핑키는 같은 와이파이여야 함 (다르면 토픽 이름만 보이고 데이터가 안 옴)
- 빅핑키 bringup 이 'Failed to set velocity mode'·'Failed to open serial port' 면 껐다 다시 켜면 됨. 도킹엔 OMX 12V 필요 (팔이 offline 이면 바퀴가 잠김)
- 아래 카메라 장치: /dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0 → usb_cam 엔 readlink -f 로 /dev/videoN
- 도킹 켜는 법 (팔 없이): [1] 빅핑키 bringup → [3] CAM=$(readlink -f /dev/v4l/by-id/usb-Sonix…Lenovo…-video-index0); [[ $CAM == /dev/video* ]] && ros2 launch mobile_robot_docking docking.launch.xml video_device:=$CAM mux:=true params_file:=$HOME/dock_snaps/docking_assembly.yaml
  → [2] ros2 launch mobile_robot_navigation navigation.launch.xml cmd_vel_out:=/cmd_vel_nav rviz:=True → [4] go_area
  → [4] (처음·테이블 옮긴 뒤) dock_teach --ros-args -p need_arm:=false → dock_make_config → dock_assembly --ros-args -p need_arm:=false. 팔과 같이 쓸 땐 [2] robot … hand_give:=false 를 켜고 mux:=false
- Claude 세션은 한 컴퓨터에 묶임: yeob 노트북 작업공간을 보려면 yeob 에서 새 세션 + Add folder (~/vicpinky_ws/src/vicpinky_voice, ~/dock_snaps)
- 마이크(MATA)는 지금 시험용으로 모바일 노트북에 꽂혀 있고, 최종은 5090 수신기 (VOICE_LLM_DESIGN 안 2)
- 칸 내용은 나중에 DB 가 앎
