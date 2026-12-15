# 다음 세션 시작 프롬프트 (12-15 17:00 갱신 — yeob 노트북 새 세션에 그대로 붙여 넣기)

---

나는 팀 프로젝트 "공구봇"의 모바일 로봇 모듈 담당 이준엽(GitHub JunYeoby)이야.
저장소 JunYeoby/gongubot_mobile_robot, 브랜치 feat/il-mission (노트북 경로 ~/vicpinky_ws/src/vicpinky_voice) 에서 작업해.
팀 저장소 addinedu-physicalai-2nd/final-repo-2 브랜치 feat/mobile-robot 의 ros_ws/src/mobile_robot/ 는 내 저장소 사본 (올릴 땐 scripts/sync_to_team.sh, 푸시는 내가 노트북에서).

[먼저 읽기 — 읽고 브리핑만 하고, 내가 확인하면 작업 시작]
1. docs/NEXT_SESSION.md 맨 위 "12-15 (D104)" — 된 것·켜는 법 (그 아래 D104′ 는 같은 날 다른 세션의 파이썬판, 안 씀)
2. docs/ENGINEERING_LOG.md D38(3T 층 구조), D91~D110 (12-14 도킹 실기 4판, 12-15 중간점 도킹·C++ 전환·라이다 바깥 측정·우리 천장 정렬)
3. docs/PRECISION_DOCKING.md, mobile_robot_docking/README.md
4. 예전 팀 저장소 addinedu-physicalai-2nd/ros-repo-2 의 ros_ws/src/fleet_agent/docking (dock_record·corridor·table_dock) + fleet_msgs/docs/record_json_format.md
   — 같은 핑키로 도킹에 성공한 방식. 줄(lane) 도킹(D103)과 중간점 기록(D104, record_all 의 D3→N15)이 이걸 따름
5. docs/PRINCIPLES.md 37~45장, docs/PORTFOLIO.md, docs/VOICE_COMMANDS.md

[어제(12-14) 끝 상태]
- 끝남: C++ ④ 팔·⑤ 미션 (실기 OK), 팀 통역 노드 mobile_robot_link (팀 브랜치에 올림, 팀원 패치 '받쳐 주기는 됐어로 끝' 반영),
  손 높이 건네기 다시 기본 켬 (원인 = 아래 카메라 초당 1장 쉬기 → 녹화 신호로 깨움, 보정 20~80%, 건네기·받기 한 바퀴 실기 OK),
  음성 명령 정리 ('받아줘'=넣기, '작업장으로 와'=구역, 형에게 보낼 표 완료)
- 도킹 준비 끝: 아래 카메라 1280×720 보정 (hand_cam.yaml), 카메라 위치 앞 13 cm·높이 61 cm·위로 36°·거꾸로 (두 마커로 계산),
  마커 = 천장 id0 18 cm(조립대) / id1·id2(오픈암 왼·오른, 아직 안 붙임) / 테이블 아래 id10 5 cm.
  가르친 자리 = mobile_robot_docking/data/dock_pose_assembly_{start,final}.json (최종 흔들림 0.1~0.3 mm·0.2°)
- 도킹 실기 4판 (D101~D103): 천장 정렬 OK, 곧게 전진해 id10 잡기 OK (66~71 cm), 도킹 서버 계산 vs 우리 계산 1.5~2.2 cm·0.0° (회전 규칙 맞음).
  고친 것: 전진 세기 버그, 와이파이 TF 늦음 → 노트북 시계 TF(odom_tf_relay, odom_local → base_local).
  최종 단계가 Nav2 연속 제어로 몸을 틀어 마커를 놓침 → **줄(lane) 방식으로 바꿈 (D103, 독립 검토 2건 같음) — 아직 실기 안 함**
- 새로 본 것 (19:54 dock_snap): **어떤 자리에서는 천장 id0(38 px)과 테이블 아래 id10(151 px)이 한 화면에 같이 보임** → 두 마커를 잇는 '겹치는 구간'이 있음.
  검토에서 짚은 위험(줄 시작점이 id10 이 확실히 보이는 곳이어야 함)을 여기서 풀 수 있을지 확인

[12-15 오전 끝 상태 (D104)]
- 중간점 도킹 코드 끝, 실기 전 (커밋 ad84708): 새 노드 dock_record_lane (최종 자리에 손으로 → 3 cm 씩 곧게 후진하며 멈춰 재고 → 데이터로 중간점),
  dock_assembly = 천장 정렬 → 전진해 id10 → 중간점에서 멈춘 채 옆 3 mm·방향 0.3° → 거의 직진(조향 1.5°) → 확인, 틀어지면 중간점까지 빠졌다 다시.
  id10 이 후진 중 사라지는 건 정상 (id0 만 3걸음 보이면 기록 끝). 독립 검토 2건 같음. 시험 285 통과.
- 자리 이름 확정 (형과): assembly · openarm_l · openarm_r. 팀 규격의 왼·오른 구분은 팀원이 고침 (나중에 확인만), 오픈암 load_tool 코드도 팀원이 올림.
  우리 음성 해석(D98)·link 의 area 'openarm' 은 오픈암 차례에 grep 으로 맞춤.

[12-15 오후 끝 상태 (D104~D110, yeob 세션) — 이걸 씀]
- 조립대 도킹 = C++ (`mobile_robot_docking`, ament_cmake): 판단은 ROS 없는 dock_core·scan_match·dock_machine·dock_io, 노드 dock_teach·dock_assembly·odom_tf_relay.
  파이썬 = 정답(parity 1e-9)·되돌리기(*_py)·dock_make_config. gtest 29 (parity 9·가짜 로봇 16·기록 4), 가짜 로봇은 실기 숫자(odom 0.15초·바퀴 0.1초·마커 흔들림)를 넣음.
- 가르치기 `dock_teach`: 최종 자리에 손으로 → 곧게 후진하며 기록 → id10 이 안 보이는 거리로 중간점(−10 cm)·시작점(+20 cm) 스스로 정함 + 최종 자리 라이다 정답 스캔.
- 도킹 `dock_assembly`: 천장 15장(가까우면 안 움직임, 앞뒤·방향만) → 곧게 중간점 → 옆 5 mm·각도 1.5° (줄 따라 빠졌다 다시) → 3° 한도 직진 → 확인 → 라이다(반지름 1 m)로 실제 자리 따로 잼.
  늦음 보상(0.25초), Nav2 도킹 서버는 `use_dock_server:=true` 때만 (시작점 위에서 좌우로 흔들다 실패, D109).
- 실기: 15:33 — 25 cm 벗어난 데서 시작해 앞뒤 +2.5·옆 +3.5 mm·−0.10° (106초). 라이다는 그때 반지름 2 m 라 겹침 56% → 1 m 로 줄임 (D110).
- 도킹만 시험 = robot 없이 `docking.launch mux:=true` + `-p need_arm:=false` (D105). 멈춤은 Ctrl+C.
- 커밋: eefd892·0d3f8b6 + 이 세션 merge (MacBook 세션 ad84708·fe16a89 와 합침).

[12-15 17:20 (D111)]
- 10판 첫 시도 3판 (+2.5/+4.7/−0.12°, +2.3/+3.2/−0.45°, −0.1/+4.3/+1.30°) → 3판 1° 넘어 멈춤. 원인 = 마무리 몇 mm 줄이 3° 기울임으로 옆을 쫓아 몸을 돎 → 기울임 0.
- 속도 3단(8·5·3 cm/s) + 핑키 식 가속 제한·끝 감속 (dock_core ramp_speed·ramp_turn, parity), 카메라 장/초 감시, 반복 중 목표 밖은 기록하고 계속. C++ 35·pytest 38.
- 아래 카메라 USB 가 죽음 (16:58 4대 다시 인식, 17:08 15 → 1.5장/초) → dmesg 로 원인 확인할 것.

[12-15 17:50 (D112)]
- 17:40 1판 OK (+3.0/+5.4 mm/−0.51°, 56초). 속도 50% 더 (speed_far 0.12·speed_enter 0.075·turn_max 0.45),
  중간점 옆 고치기를 핑키 corridor.match 의 go_to 처럼 한 번에. 핑키 park 의 '가까울 때만 마커 믿기'·중간점 라이다 정답은 후보.

[12-15 18:10 (D113)]
- 17:48 1판: 중간점 옆 +46.4 → −13.3 → +6.6 → −3.2 mm = 매번 1.3~1.5배 넘어감, 곧게 간 앞뒤는 정확 → 회전 오차. 가짜 로봇 재현 OK.
- 회전 보정 `yaw_scale` + 재기 `calib_turn_deg:=10.0` (id10 마커로, 라이다 안 씀 — 사용자: 공장은 사람이 지나다녀 라이다 판단 안 됨). 파일 ~/dock_snaps/odom_calib.json 자동.

[12-15 18:55 (D114)]
- 회전 보정 ×0.94 (가설 틀림, 값은 씀). 18:11 10판 5판 목표 안, 넘어감은 그대로 → 방향 고정 heading_hold (핑키 phi_fixed) + 찍은 시각으로 재기.

[12-15 19:10 (D115)]
- 카메라 늦음 0.90초 (일정) → 재기 한도를 늦음만큼 늘림, 들어가는 줄 실시간 보정은 '찍을 때 자세' 와 짝지음.
- 중간점 옆 1.3배 넘어감은 그대로 → 마커 검은 사각형 크기(id10 5 cm·id0 18 cm 로 설정)를 자로 확인 중 (여백 포함이면 3.75 cm = 1.33배).

[다음 할 일 — 순서]
0. (끝남) 회전 보정 재기 (calib_turn_deg:=10.0) → 값 확인 → 1판 (중간점 재기 2번 안인지)
1. 조립대 10판 다시 (빨라진 속도, 첫 판은 눈으로): `dock_assembly --ros-args -p need_arm:=false -p repeat:=10` → ~/dock_logs/dock_assembly.jsonl 읽고 평균·퍼짐·카메라−라이다 정리 (사람은 1 m 밖)
2. 가르치기에 '라이다 정답 찍기 전 카운트다운' (사람이 비키게), 중간점 고르기 기준(D104′ pick_mid: 잡힘 비율·흔들림·화면 끝 여유) 가져올지
3. 오픈암 왼·오른 (openarm_l·openarm_r): 천장 id1·id2 + 기둥 판 마커 → 같은 가르치기(자리 이름 -p station:=…)로 → mm 목표

[(지난) 오늘 할 일 — 12-15 13:20 판]
1. 노트북: git pull → venv 빌드 → 조립대 줄 기록 실기 (dock_record_lane, 로봇을 최종 자리에 손으로 반듯하게) → 걸음별 표·중간점 확인
   - 안 되면 추측 말고 로그·기록 json(~/dock_snaps/dock_lane_assembly.json)·사진으로 원인부터
2. 조립대 도킹 실기 (dock_assembly) → 되면 반복 정밀도 10번, 트레이 위치를 자로 (목표 ±1 cm·±1°, D97)
3. 오픈암 왼·오른 도킹 (openarm_l·openarm_r): 천장 id1·id2 + 기둥 판 마커 붙이기 → dock_snap 으로 보이는지 → 같은 기록 도구(자리 이름으로)로 중간점
   - 허용 오차 계산에 필요한 숫자(칸 안쪽 크기, 공구 폭, 바퀴 축 → slot1·2 중심 거리)는 그때 사용자가 잼
4. (뒤로) 링크 go_area → 도킹, 아래 카메라 같이 쓰기(camera_source:=topic), 맵(SLAM)+Nav2 로 시작점 근처까지
- 안 할 것 (내 결정): /mobile/slots, /mobile/pose
- 작은 것: dock_snap 이 카메라를 다른 프로그램이 잡고 있으면 '못 찾음' (안내 문구), track_marker 가 끌 때 exit -11 (해 없음), dock_assembly 끝날 때 'exception never retrieved' 정리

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
  터미널 번호는 1 빅핑키 bringup, 2 robot, 3 도킹 launch, 4 실행 — 번호를 늘리지 말고 이 안에서.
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
- 도킹 켜는 법 (팔 없이): [1] 빅핑키 bringup → [3] ros2 launch mobile_robot_docking docking.launch.xml video_device:=$CAM mux:=true params_file:=$HOME/dock_snaps/docking_assembly.yaml
  → [4] (처음·테이블 옮긴 뒤) dock_teach --ros-args -p need_arm:=false → dock_make_config → dock_assembly --ros-args -p need_arm:=false. 팔과 같이 쓸 땐 [2] robot … hand_give:=false 를 켜고 mux:=false
- Claude 세션은 한 컴퓨터에 묶임: yeob 노트북 작업공간을 보려면 yeob 에서 새 세션 + Add folder (~/vicpinky_ws/src/vicpinky_voice, ~/dock_snaps)
- 마이크(MATA)는 지금 시험용으로 모바일 노트북에 꽂혀 있고, 최종은 5090 수신기 (VOICE_LLM_DESIGN 안 2)
- 칸 내용은 나중에 DB 가 앎
