# 다음 세션 인수인계 (모바일 로봇 모듈 전체)

마지막 갱신: **2026-12-17 23:30** · 담당: 이준엽 (GitHub `JunYeoby`) · 저장소: `JunYeoby/gongubot_mobile_robot` (노트북 `~/vicpinky_ws/src/vicpinky_voice`)
**작업 브랜치: `feat/il-mission`** (`feat/il-ros` 에서 땀: 미션에 모방학습 연결, D40 — **실기 확인 전**). `feat/il-ros` 는 로봇에서 확인 끝, main 에 합쳐도 됨

새 세션은 이 문서 → `docs/ENGINEERING_LOG.md`(결정 기록, 모방학습은 D29~D37) 순서로 읽고 시작한다.

## ★ 12-18 02:20 (D152) — 현장 화면 mobile_robot_hmi (포트 8090, robot.launch 가 같이 켬). 빌드 전
- 화면: 지금 하는 일 · 위치(단순 평면도) · 로그. 아침 빌드에 mobile_robot_hmi 넣기 → 브라우저 http://localhost:8090 → 로봇 점이 평면도와 맞는지 보기.

## ★ 12-17 밤 (D150·D151) — 문 통과 두 가지 준비, 실기 전. 아침 순서는 docs/HANDOFF_1218_morning.md
- 노트북 파일만 바뀜 (git 커밋 안 함): 아침에 `git checkout -b feat/nav-smac-rpp` → 빌드·검사 → 실기 → 커밋.
- 1순위 `nav:=smac` (Smac Hybrid-A* + RPP), 차선책 `door_transit:=true` (go_area 가 작업장 문을 '서서 보고 곧게'). 둘 다 빼면 오늘 저녁 설정.
- 터미널 3 은 꼭 `mux:=true`. 실행은 `gar <자리> [true]` (기록 nav_dbg/). 원인·결정은 ENGINEERING_LOG D150·D151.

## ★ 12-17 17:40 (D148·D149) — go_area C++ 액션 서버 · 새 맵 · 칸 옮기기(move_to_aux) · 파이썬 정리. 노트북 빌드·실기 전
- **먼저**: 이 변경은 패치로 넣음 → 빌드 (interfaces → docking·navigation·mission·arm·link·voice·bringup·perception) → `colcon test` (gtest).
- 터미널이 바뀜: marker_watch 는 docking.launch 가 같이 켬 (터미널 2 = 빌드·Nav2). go_area_server 는 navigation.launch 가 같이 켬.
- 새 맵 map_1217_clean → **모든 자리 좌표 다시**: 오픈암 대기 자리(빨간 화살표, 입구를 봄) `save_area name:=openarm`, 조립대 `name:=assembly -p back:=0.15`,
  작업장 `name:=workspace` → 빌드 → `colcon test --packages-select mobile_robot_navigation` (맵 빈 칸·몸 여유 검사).
- 실기 순서: ① `ros2 action send_goal /go_area … "{area: openarm}" --feedback` ② 오픈암 칸에서 `{area: workspace}` (undock → 출구 → Nav2)
  ③ 칸에 도구 하나 두고 `/mission/request {"cmd":"move","tool":"axe","from":1,"to":2}` (팔 천천히, 비상정지) ④ link 로 move_to_aux.
- 할 일: 조립대 가르친 값(~/dock_snaps 12-15)을 저장소로 (가짜 로봇 시험 숫자 같이), main 의 take_tool·/mobile/slots.

## ★ 12-17 15:40 — 다음 세션 할 일 (새 세션은 docs/NEXT_SESSION_PROMPT.md 부터)
1. (팀 맵 뒤) 대기 자리·출구 save_area → go_area openarm (Nav2 → openarm_dock / undock → Nav2) → mobile_robot_link 연결.
2. 공구 칸 옮기기: slot1 = 사용자에게 건넬 때 두는 칸 (받쳐줘 트레이 옆), slot2 = 항상 빈 칸 (팔 안쪽).
   오픈암 도킹 뒤 OMX 로 slot1 공구 → slot2, 오픈암이 slot2 에서 가져감. tray_seq 쥐는 점 몸통 각: 트레이 +12°, slot1 −5°, slot2 −22°.

## ★ 12-17 15:20 (D147) — 오픈암 끝: 대기 자리(비뚤게 38 cm·21°)에서 도킹 성공 −0.2/+0.4 cm/+0.17°. 언도킹·출구 직진도 실기 확인
- 남은 것: ① 커밋 (JunYeoby, 아래) → sync_to_team.sh ② 팀 맵에 입구(화살표 자리)·출구 (3.73, −0.80) save_area → go_area 연결
  (사용자 결정 12-17: 언도킹 뒤로 갈 때 달리며 위치 고치기는 안 넣음 — 1.28 m·옆 2 cm, 관문에서 다시 맞춤, Nav2 undock 과 같은 방식.
   기록 '관문까지 뒤로: 옆 X cm' 가 4~5 cm 를 자주 넘으면 그때 추가.)

## ★ 12-17 15:00 (D146) — 길 v12: 시작 = 통로 밖 화살표 자리 (짧은 녹화를 앞에 붙임). 입구 검사 기본값으로 실기 전
- 이 화살표 자리가 Nav2 입구 대기 자리 → 팀 맵 save_area. 출구 대기 자리 (3.73, −0.80) 도.

## ★ 12-17 14:30 (D145) — 오픈암 도킹·언도킹·출구 직진 실기 모두 성공 (도킹 −0.3/+0.4 cm/−0.25° 58 초)
- 다음: 팀 맵 입구·출구 대기 자리 save_area → go_area 연결, 커밋 (JunYeoby) → sync_to_team.sh.

## ★ 12-17 14:40 (D144) — 언도킹 undock:=true (칸=충전·home → 출구), 출구 검사에 칸 판, 출구 −10° 비낌. 실기 전
- 실기: 칸 안에서 `openarm_dock ... -p undock:=true` → 출구 도착 지도 자세 확인. transit 도 같은 출구.

## ★ 12-17 14:15 (D143) — 출구 몸 검사 static 지도·exit_len 0.5, 관문 마커는 끝 오차로만 학습, 방향 1° 넘으면 칸 자리 학습 안 함

## ★ 12-17 14:10 (D142) — 실기 성공 0.0/+0.9 cm/−0.32° 61 초. 길 v11 (L2 왼쪽 25 cm). transit:=true → 관문에서 1.0 m 더 직진 = 출구 (Nav2 로)
- 할 일: v11 실기 → transit 실기 → 출구·입구 자리를 팀 맵에 save_area → go_area (Nav2 → openarm_dock → Nav2). 커밋·팀 동기화.

## ★ 12-17 13:55 (D141) — 서는 곳 스르륵 (decel_stop 0.10), 곡선 앞 미리 감속, 길 v10 (L2 왼쪽 15 cm). 실기 전. v9 = openarm_route_v9_backup.txt

## ★ 12-17 13:45 (D140) — 길 v9 (L2 직선), 곡선 빠르게 (가짜 로봇 54 초), 관문 지나침 고침. 실기 전
- 되돌리기: 길 v8 = ~/dock_snaps/openarm_route_v8_backup.txt, 예전 속도 = `-p curve_w:=0.08 -p w_max:=0.35 -p use_vcap:=true`.

## ★ 12-17 13:20 (D139) — 칸 기준 받아들임 · 칸 자리 학습 · 마커 불일치 검사. 실기 2~3번으로 옆 오차가 줄어드는지 볼 것
- 학습 파일 `~/dock_snaps/openarm_learn.txt` (앞 왼 m), 마커 `~/dock_snaps/openarm_markers.txt` (예전 것 openarm_markers_backup_1250.txt).
- 학습 끄기 `-p learn:=false`, 처음으로 = 학습 파일 지우기.

## ★ 12-17 12:50 (D138) — 길 v8 (L2 왼쪽 8 cm), 달릴 때 odom 회전 고침, 마커 6장, 달리는 스캔 기록. 실기 전
- 할 일 ① 빌드 → v8 로 실기 (지금 길은 통로 안 시작이라 `-p entry_lat:=0.08 -p entry_head_deg:=10.0`) ② 통로 밖 대기 자리부터 다시 녹화
  ③ 사진(marker_watch) ↔ 기록 path 벽시계 맞춰 자리별 정답지 만들기 ④ 대기 자리 save_area → go_area.
- 되돌리기: `-p drive_yaw_scale:=1.0` (예전 odom), 길 v7 = `~/dock_snaps/openarm_route_v7_backup.txt`.

## ★ 12-17 12:10 (D137) — 오픈암 조향 고침(곡률 미리+되먹임) · 2번 곡선 끝 방향 맞춤 · 대기 자리 합류. 실기 전
- 할 일 ① 빌드 → 지금 길(v7, 통로 입구 시작)로 실기: "다시 돌기" 가 관문 말고 없는지, 곡선이 덜 흔들리는지
  ② 통로 밖 넓은 곳(입구 0.8~1 m 앞)에서부터 다시 녹화: [2] `ros2 bag record -o ~/dock_logs/openarm_route_<시각> /odom /scan_filtered < /dev/null`
  + 텔레옵으로 대기 자리 → 통로 → 칸 → `build_openarm_route <bag> ~/dock_snaps/station_openarm_final_195143.json`. 작업장 갈래도 같이 녹화
  ③ 대기 자리를 팀 맵에 save_area → go_area: Nav2 → openarm_dock (구역 안은 Nav2 끔).
- 새 값 (motion.yaml): k_head 2, k_lat 2, ff_lag 0.25, w_max 0.35, wall_ramp 0.15, join_len 0.6, join_margin 0.03, entry_lat 0.04.

## ★ 12-17 11:20 (D136) — 오픈암: 관문 방향 = 라이다+id2, 칸 안은 방향만 지키며 곧게, 곧은 길 0.25 m/s (가짜 로봇 70 초). 실기 전
- 터미널: [1] bringup · [3] docking.launch mux:=true video_device:=Lenovo · [2] 빌드 → `marker_watch --ros-args -p save_every:=0.5` (마커를 도킹으로 보냄) ·
  [4] `openarm_dock --ros-args --params-file $(ros2 pkg prefix mobile_robot_navigation)/share/mobile_robot_navigation/config/motion.yaml`
- 로그에 `🧭 L3 방향: 라이다 …, id2 … → …` 가 나오면 마커가 쓰인 것. 끝에 `📚 관문 마커 기준` 으로 기준값 고침.
- 다음: 실기 확인 → 1번 코너 다시 가르치기(빠르게) → go_area 연결 → 커밋.

## ★ 12-16 22:20 (D135) — 오픈암 첫 완주 성공 (옆 +2.4 cm·0.59°, 162 초) → 속도 올림 (가짜 로봇 90 초) · motion.yaml. 실기 확인 전
- 실행 (bringup·docking.launch mux:=true 켠 뒤): `ros2 run mobile_robot_navigation openarm_dock --ros-args --params-file $(ros2 pkg prefix mobile_robot_navigation)/share/mobile_robot_navigation/config/motion.yaml`
- 다음: ① 빠른 판 실기 (1번 코너·3번 콘센트 보기, "더 돌기" 사라졌는지) ② id2 최종 확인 (라이다로 맞추고 마커로 확인) ③ go_area 의 openarm (Nav2 → 통로 입구 20 cm 뒤 → openarm_dock) ④ 조립대 dock_assembly 를 motion.yaml 로 ⑤ 커밋·팀 동기화.

## ★ 12-16 21:50 (D134) — 오픈암 도킹 = 사람이 몬 길 그대로 (1번 코너 책상 상판 충돌 뒤). 실기 다시
- 2D 라이다는 책상 상판을 못 봄 → 로봇은 사람이 지나간 몸 자리만 감 (제자리 회전도 사람이 돈 곳만). 길이 마음에 안 들면 그 길로 다시 몰아 녹화:
  [노트북 4] `ros2 bag record -o ~/dock_logs/openarm_route_<시각> /odom /scan_filtered < /dev/null` 켜고 텔레옵으로 통로 입구 → 칸 → Ctrl+C,
  최종 자리 `station_snap` → `ros2 run mobile_robot_navigation build_openarm_route ~/dock_logs/openarm_route_<시각> ~/dock_snaps/station_openarm_final_<…>.json`.
- 3번 코너는 지금 녹화(19:43)가 일찍 꺾은 길이라 콘센트를 다시 밟을 수 있음 → 볼 것.

## ★ 12-16 22:00 (D133) — 오픈암 도킹 C++ 노드 (`openarm_dock`). 노트북 빌드·첫 실기는 12-17 학원에서
- **먼저 (노트북)**: 이 채팅이 파일을 노트북에 넣음 (12-16 밤 노트북 꺼져서 못 넣었으면 다음 대화 첫 일). 지울 파이썬:
  `mobile_robot_navigation/mobile_robot_navigation/openarm_core.py`, `mobile_robot_navigation/scripts/openarm_dock`, `tests/sim_openarm_dock.py`.
  길 파일 `~/dock_snaps/openarm_route.txt` (C 선 20 cm 옮긴 판).
- [노트북 2] 빌드·시험: `cd ~/vicpinky_ws && source ~/venvs/mobile_robot/bin/activate && python -m colcon build --packages-select mobile_robot_navigation && colcon test --packages-select mobile_robot_navigation --ctest-args -R test_openarm && colcon test-result --verbose`
- 실기: [빅핑키 1] `ros2 launch vicpinky_bringup bringup.launch.xml` · [노트북 3] `ros2 launch mobile_robot_docking docking.launch.xml mux:=true` ·
  로봇을 통로 입구에 안쪽 보게 · **칸 안 비우기** · [노트북 4] `ros2 run mobile_robot_navigation openarm_dock` (끝: 4 → 3 → 1 Ctrl+C).
- 첫 실기에서 잴 것: 3번 회전 여유·콘센트 (줄자), 서는 미끄러짐 → `-p stop_lead:=`, 최종 겹침 비율 → `final_inlier`, 최소 회전 → `turn_min`.
  기록 `~/dock_snaps/openarm_dock_<MMDD_HHMMSS>.log` (say·path·final_err 줄).
- 그 뒤: go_area openarm 연결, 커밋 (JunYeoby), 팀 동기화.

## ★ 12-16 21:30 (D132) — 오픈암 도킹 새로 (bag 지역 지도 + 곧은 ⊐ 길 + 지도 겹치기, 재시도 없음). 가짜 로봇 끝 오차 0.5 cm 안. 실기 전
- 길 파일: `~/dock_snaps/openarm_route.json` (다시 만들기: `ros2 run mobile_robot_navigation build_openarm_route ~/dock_logs/openarm_route_1943 ~/dock_snaps/station_openarm_final_195143.json`).
- 실행: (D133 C++ 판으로 바뀜, 위 참고).
- 첫 실기에서 잴 것: 3번 회전 때 콘센트·오른쪽 여유(줄자), 서서 잰 방향이 1초 뒤 다시 잰 값과 같은지, 서는 미끄러짐 → `stop_lead`,
  최종 겹침 비율·rms (가짜 로봇 0.43~0.56) → `final_inlier`, 최소 회전 속도 → `turn_min`, 라이다 끊으면 서는지.
- 그 뒤: go_area 의 openarm (`go_areas` 에 openarm, areas.yaml), 4문서·팀 동기화.

## ★ 12-16 18:00 (D128~D131) — 오픈암 가르치기·첫 도킹 성공(옆 +5.6 cm, odom 만), go_area 서버 연결·빠지기·작업장, 라이다 TF 범인 찾음
- **먼저 빌드 확인** (커밋은 빌드 전): `python -m colcon build --packages-select factory_interfaces mobile_robot_navigation mobile_robot_link mobile_robot_voice mobile_robot_bringup`.
  factory_interfaces 는 팀 e8155c5 (`git -C ~/team/final-repo-2 checkout e8155c5 -- ros_ws/src/factory_interfaces`).
- 한 사이클 (서버와): [1] bringup · [3] docking.launch mux:=true · [4] Nav2+RViz · [2] `ros2 launch mobile_robot_voice tts.launch.xml & ros2 run mobile_robot_link link_node`
  → 5090 ai_service --mic + main_service → "핑키야, 부품 세 개 작업장으로 갖다줘". 혼자 시험은 `ros2 topic pub --once /mobile/task/command …` (link README).
- 노트북에 robot_state_publisher 가 또 떠 있으면 끄기 (`ps aux | grep robot_state_publisher`) — tf2_echo base_footprint laser_link 가 0.000 이어야 함 (D130).
- 오픈암: 가르치기 `ros2 run mobile_robot_navigation openarm_teach` (최종 자리에 두기만), 도킹 `-p mode:=dock -p start_fix:=false` (가르친 start 그대로일 때).
  다음 = 라이다 teach & repeat (꺾는 곳 ICP, `repeat_core.py` 초안 있음) + 허용 오차 정하기 → go_areas 에 openarm.
- 남은 것: AMCL 다시 확인 (D130 뒤), 로봇 뒤 라이다에 늘 0.38 m (몸 부품?), 카메라 늦음, 도킹 뒤 손으로 옮기면 `rm ~/.ros/mobile_dock_state`.

## ★ 12-16 14:15 (D125~D127) — Nav2 → 도킹 → SUCCEEDED 실기 성공 (home→assembly, 도킹 −0.2/+1.8 mm/−0.02°). 다음 = 오픈암 도킹
- 켜는 법 (터미널 1 빅핑키 bringup · 3 도킹 launch mux:=true · 2 Nav2+RViz · 4 실행):
  [2] `ros2 launch mobile_robot_navigation navigation.launch.xml cmd_vel_out:=/cmd_vel_nav rviz:=True` → 2D Pose Estimate
  [4] `ros2 run mobile_robot_navigation go_area --ros-args -p area:=assembly` (도킹까지), `-p area:=workspace -p dock:=false` (node5·6 경유)
- 노트북↔빅핑키 랜선 (hardware/vic1): 선을 꽂거나 뺀 뒤엔 빅핑키 새 터미널에서 bringup. 빅핑키 WHEEL_BASE 0.505 (도킹 회전 보정 파일 없음).
- 오픈암: 자리 하나(`openarm`, 임시 좌표). 순서 = 마커(천장 id1·근접 마커) 붙이기 → dock_teach 로 가르치기 → 도킹 시험 → stop_at_start + save_area 로 openarm 저장 → areas.yaml 에 dock: openarm.
- 할 일: amcl 이 돌아도 안 모임(D126), 카메라 늦음 0.4~1초, go_area 를 link 에 (main_service TaskCommand → SUCCEEDED), 라이다 바깥 측정 계속 '못 믿음'.

## ★ 12-16 00:15 (D124) — 팀 맵 + Nav2 수정본 설정 → `mobile_robot_navigation` (도메인 53, 팀원 묶음은 60 이라 고침)
- 다음 (학원): vic1·노트북 도메인 53 확인 → `ros2 run mobile_robot_navigation make_nav2_safe.sh` → bringup → `start_nav.sh` → RViz 위치 찍고 문 통과.
- 그 뒤 팀 저장소 `feat/mobile-robot` 에 `scripts/sync_to_team.sh` 로 반영·push. 구역 이름은 팀원 것 확인 후 go_area 연결.

## ★ 12-15 23:55 (D123) — 20:37 5판 모두 목표 안, 2~5판 15~16초 한 번에(다시 들어감 0). 치우침 학습 반영 60% → 30% (출렁임 줄이기). 커밋·푸시함 (노트북 밖에서)
- 노트북에서 먼저: 저장소에 커밋 안 된 같은 변경이 있음 → `git stash && git pull && git stash drop` (pull 뒤 `git status` 가 깨끗해야 함).
- 다음: 빌드 → 5판 → id10 근처 '뚝' 없어졌는지 눈으로, 옆 퍼짐(20:37 ±13.9 mm)이 줄었는지. id0 크게 다시 인쇄는 필요 없음(20:37 근거).

## ★ 12-15 20:40 (D122) — 20:25 5판 모두 목표 안·2~5판 14~15초 한 번에. id10 근처 '뚝'(최고 속도를 한 틱에 절반) → S자로 서서히 + 최종 옆 치우침 학습

## ★ 12-15 20:25 (D121) — 시작점부터 최종까지 한 번에 (멈춤·제자리 회전·후진 없음). 옆 ±3 cm·각도 ±1° (사용자). 가짜 로봇 12~13초
- 다음: 5판 실기 → 천장(id0) 흔들림이 크면 id0 을 45 cm 로 다시 인쇄할지 결정 → 커밋.

## ★ 12-15 20:10 (D120) — 19:53 5판 모두 목표 안. 보이면 그대로 들어가기(멈춤·뒤로 빠짐 없이, 절반 속도) + 시작점 줄 치우침 학습(+2.7 cm) + 휘청 줄이기
- 다음: 5판 → 치우침 학습 뒤 판마다 '👀 id10 보임' 옆이 작아지는지, 서지 않는지. 커밋.

## ★ 12-15 19:55 (D119) — 19:43 4판 목표 안·다시 나감 0. 한쪽 바퀴 휘청 → 최소 회전 반경 0.5 m, 천장은 방향만(앞뒤 3번 실패), 앞뒤 넉넉히 2 cm

## ★ 12-15 19:45 (D118) — 19:27 5판 모두 목표 안, 들어가기 '앙탈'·끝 3~4° → 위치만 따라가기·회전 부드럽게·5° 까지 제자리 마무리

## ★ 12-15 19:35 (D117) — compose 로 사진 늦음 없어짐 (19:17 38초·−0.4/+4.5 mm/+0.11°). S자·0.2 m/s·재기 10장·옆 고치기 이어진 곡선(독립 검토 Z)·side_gain 0.75 → 5판 확인

## ★ 12-15 19:15 (D116) — 카메라+마커 인식 한 프로세스 (compose 기본, 되돌리기 compose:=false). 큰 영상이 프로세스 사이에서 끊기고 늦게 몰려 와 넘어감 → 확인 중

## ★ 12-15 19:10 (D115) — 카메라 늦음 0.90초: 더 기다리기 + 사진을 찍을 때 자세와 짝짓기. 중간점 1.3배는 마커 크기 확인 중

## ★ 12-15 18:55 (D114) — 회전 보정 ×0.94 (원인 아님) → 방향 고정(핑키 phi_fixed)·찍은 시각으로 재기
- 18:11 10판: 5판 목표 안 (앞뒤 −0.5±3.7·옆 +4.7±1.2 mm·+0.3±0.5°), 6판 천장 3번 실패, 그 뒤 카메라 선 빠짐.
- 다음: 빌드 → 10판 → 중간점·천장 재기 횟수 확인.

## ★ 12-15 18:10 (D113) — 중간점 들락날락 원인 = 회전이 odom 보다 1.3~1.5배 → 회전 보정 (id10 으로 잼, 라이다 안 씀)
- 재기: `dock_assembly --ros-args -p need_arm:=false -p calib_turn_deg:=10.0` (첫 중간점에서 ±10°) → `~/dock_snaps/odom_calib.json` → 다음부터 자동.
- 다음: 잰 값 확인 → 1판 → 10판. 값이 1에서 많이 멀면 빅핑키 bringup 바퀴 사이 거리 고치기를 팀과 결정.

## ★ 12-15 17:50 (D112) — 17:40 1판 +3.0/+5.4 mm/−0.51°·56초 → 속도 50% 더 (12·7.5 cm/s, 회전 0.45) + 중간점 옆 고치기 한 번에 (핑키 go_to)
- 다음: 빌드 → 1판 눈으로 → 10판 → jsonl 정리. 후보: 핑키 park 의 '가까울 때만 마커 믿기', 중간점 라이다 정답(가르치기 다시 필요).

## ★ 12-15 17:20 (D111) — 10판 첫 시도: 3판 뒤 멈춤 → 고침, 빠르게
- 3판: 앞뒤 +2.5·+2.3·−0.1 mm / 옆 +4.7·+3.2·+4.3 mm / 각도 −0.12·−0.45·**+1.30°** (94·60·53초). 3판이 1° 넘어 반복 멈춤.
- 고침: 마무리 몇 mm 줄은 기울임 0 (+1.30° 원인), 속도 3단 (멀리 8·들어가기 5·마무리 3 cm/s) + 핑키 식 가속 제한·끝 감속,
  카메라가 느려지면 원인을 말하고 멈춤, 반복 중 '목표 밖'은 기록하고 계속. 가짜 로봇 54 → 32초.
- 카메라: 16:58 노트북 카메라 4대 한꺼번에 다시 인식, 17:08 아래 카메라 15 → 1.5장/초 뒤 죽음 → **USB 확인 (sudo dmesg)**.
- 다음: 빌드 → 10판 다시 (처음 1판은 빨라진 속도 눈으로 확인, "멈춰" 준비) → jsonl 정리. 라이다 겹침 28~57% (사람 1 m 밖 확인), 카메라−라이다 앞뒤 −6 mm 치우침 확인.

## ★ 12-15 (D104) — 조립대 도킹: 뒤로 빠지며 가르치기 + 중간점
- 12-14 저녁 D100~D103: 아래 카메라 보정(fx 748), 도킹 패키지 `mobile_robot_docking`, odom_tf_relay(D102), 줄 방식(D103, 실기 전).
- **D104 (사용자 안)**: `dock_teach` = 최종 자리에 손으로 두면 로봇이 곧게 후진하며 중간점·시작점을 스스로 정해 기록.
  `dock_assembly` = 천장 → 곧게 중간점 → **테이블 밖에서 줄에 맞춤** → 3° 한도 직진 → 확인 (옆 1 cm 넘으면 빠졌다 다시).
  판마다 `~/dock_logs/dock_assembly.jsonl`, `-p repeat:=10` 반복 측정. 가짜 로봇 시뮬 OK, **실기 전**.
- **D105~D107**: 도킹만 시험 = `docking.launch mux:=true` + `-p need_arm:=false` (robot 없이). /odom best effort.
  **도킹 C++ 전환 (D107)**: dock_teach·dock_assembly·odom_tf_relay = C++ (판단은 ROS 없는 dock_core·dock_machine·dock_io, gtest 20개),
  되돌리기 `*_py`. 패키지가 ament_cmake 로 바뀜 → 노트북 `rm -rf build/mobile_robot_docking install/mobile_robot_docking` 뒤 빌드.
- 12-15 실기까지: 가르치기 파이썬판으로 id10 45.5 cm 까지 보임·중간점 35.1 cm 기록 (흔들림 옆 1.5 mm·0.58°), 시작점으로 가다 /odom 공백으로 멈춤 → C++ 로 다시.
- **14:55 C++ 첫 도킹 실기 OK**: 앞뒤 −3.6·옆 +2.6 mm·+0.80°, 61초 (조립대 목표 안). 중간점 회전이 왔다 갔다 → **D108 고침** + **라이다 바깥 측정**.
- **D109**: 천장 정렬 = 우리 상태 머신 (Nav2 도킹 서버가 시작점 위에서 좌우로 흔들다 실패), dock_make_config 카메라 각도 = 가르칠 때 값.
- 다음: 빌드 → **가르치기 다시** (라이다 정답 스캔 저장) → dock_make_config → 도킹 1판 (바닥 테이프+자로 카메라·라이다 확인)
  → `-p repeat:=10` → jsonl 읽고 정리 → 오픈암 좌·우 (mm, 기둥 판 마커).

## ★ 12-15 13:10 (D104′, MacBook 세션 파이썬판 — 실기 안 함, 위 C++ 판으로 대체)
- 새 노드 `dock_record_lane`: 최종 자리에 손으로 → 곧게 후진하며 걸음마다 재고 → 중간점을 데이터로 고름 → `~/dock_snaps/dock_lane_assembly.json`.
- `dock_assembly`: 중간점에서 멈춘 채 옆·방향을 다 맞추고 거의 직진 (조향 1.5°), 틀어지면 중간점까지 빠졌다 다시. 기록이 없으면 시작 안 함.
- 자리 이름 확정 (형과): `assembly`·`openarm_l`·`openarm_r` (팀 규격 고침은 팀원이, 우리 음성 해석·link 의 `openarm` 은 오픈암 차례에 grep 으로 맞춤).
- 이 세션은 MacBook 에 묶여 있어 yeob 노트북을 못 봄 → yeob 에서 새 세션으로 이어감.

## ★ 12-14 밤 끝 상태 — 내일 시작은 docs/NEXT_SESSION_PROMPT.md
- 도킹 (D99~D103): Nav2 docking_server(천장 정렬) + 우리 줄(lane) 방식(최종). `mobile_robot_docking` (dock_core 시험 22개).
  실기: 천장 정렬·전진해 id10 잡기 OK, 최종 단계는 줄 방식으로 바꾼 뒤 **아직 실기 안 함**. 19:54 사진: 천장 id0·테이블 id10 이 한 화면에 같이 보이는 자리 있음.
- 켜는 법 (터미널 4개): [빅핑키] bringup / [노트북 2] `robot dry_run:=false arm_teleop:=true hand_give:=false` /
  [노트북 3] `ros2 launch mobile_robot_docking docking.launch.xml video_device:=$CAM` (CAM=readlink -f 아래 카메라 by-id) / [노트북 4] `ros2 run mobile_robot_docking dock_assembly`
- 손 높이 건네기 기본 켬 (D94), 음성 명령 정리 (docs/VOICE_COMMANDS.md, D98), 팀 저장소 feat/mobile-robot 에 올림 (sync_to_team.sh).

## ★ 12-14 오전 (D83·D84)
- 끝: 라이다 전선 정리·아래 카메라 쐐기 고정 (사용자). 도킹 = **천장 마커** (4X4_50 18 cm, id 0·1·2), 사진 도구 `scripts/dock_snap.py` (D83).
- **C++ ④ 팔 노드 (D84, 실기 OK D88)**: 기본 `arm_node`(C++), 되돌리기 `robot … arm_node:=arm_node_py`.
  노트북: `rm -rf build/mobile_robot_arm install/mobile_robot_arm` 뒤 빌드 (패키지가 ament_python → ament_cmake).
- 도킹 결정 (D87): 천장 마커로 다가감 → 오픈암 기둥에 단 판 마커로 마지막 맞춤, 우리 노드(ROS 없는 core + 얇은 노드).
- **C++ ⑤ 임무 노드 (D89, 실기 OK D90) → C++ 전환 ①~⑤ 끝**: 기본 `mission_node`(C++), 되돌리기 `robot … mission_node:=mission_node_py`.
  노트북: `rm -rf build/mobile_robot_mission install/mobile_robot_mission` 뒤 빌드 (approach 도 같이 다시 빌드됨).
- **팀 서버 연결 `mobile_robot_link` (D91)**: 팀 TaskCommand ↔ 우리 임무, `robot link:=true` (기본 끔). 팀 저장소 `feat/mobile-robot` 의 `ros_ws/src/mobile_robot/` 로 올림.
  빌드에 factory_interfaces 필요. 임무는 task_id 가 오면 `/mission/event` 로 결과.
- **손 높이 건네기 (D92~D94)**: 기본 켬. 아래 카메라는 보정·녹화 중(/handover/record start)엔 전부 인식 (D93). 보정: `give_setup`(팔 노드, w/x 한 칸씩, 지금 20~80%) → 이리 와 → `give_sweep`. 건넴 거리 D=1.04 (이리 와 정지 거리).
  12-14 15:14 실기: 이리 와 → 정책 집기 → 손 높이로 건넴 → 갖다놔 손 높이로 받음 → 1번 칸, 한 바퀴 정상 (터미널 4개). 받기 확인은 정책 노드 필요.
- 남은 순서: 기둥 판·마커 붙이기 → 체커보드 보정 → 먼저 잴 것 3가지(D86) → 도킹 노드 / give_setup 다시.

## ★ 12-10 끝 상태 (D57~D81) — 다음 주 바로 볼 것
- **된 것 (실기)**: C++ ①바퀴 중재 ②정책 실행(policy_executor, 기본 `--executor cpp`) ③이리 와(approach_node, 한 번만 오기) +
  손 건네기(가져와줘·넣어줘 손 높이 2/2) + 이름으로 넣기("드라이버 1번 칸에 갖다놔"). 위 카메라 정답 사진에 맞춰 고정(2~7px).
- **⚠️ 다음 주 최우선 = 정밀 도킹 (mm)**: 오픈암 좌(·우) = slot1·2 에 공구를 좌표로 실음, 조립 작업대 옆 = 새 트레이(10×14 cm, OMX 오른쪽)에 완성품을 좌표로 놓음 → `docs/PRECISION_DOCKING.md`. 새 세션 시작 프롬프트 = `docs/NEXT_SESSION_PROMPT.md`.
- **다음 주 순서 (도킹과 함께)**: ① 아래 카메라 45° 쐐기(`hardware/hand_cam_wedge/`) 붙이기 → give_setup 다시 + 그 카메라에 보이는 자리에 도킹 마커를 만들어 붙임 ② 라이다 둘레 전선 정리
  ③ 넣어줘 이름 받기 정리 + DB 문서 ④ C++ ④ 팔 노드 ⑤ C++ ⑤ 미션 (2번 칸 블렌딩 비교는 틈틈이)
- **켜는 법 (터미널 4개)**: [빅핑키] `ros2 launch vicpinky_bringup bringup.launch.xml` (모터 포트 실패면 다시) /
  [노트북 1] `robot dry_run:=false arm_teleop:=true policy_slots:=1,2 hand_give:=true` / [노트북 2] `ros2 run mobile_robot_policy_executor policy_executor` /
  [노트북 3] il_ros venv + PYTHONPATH → `HF_HUB_OFFLINE=1 python3 mobile_robot_arm/scripts/il_policy_node.py --slot1 leeswallow/act_grasp_slot1 --slot2 leeswallow/act_grasp_slot2`
- **손 건네기 실기 (D79)**: 가져와줘·넣어줘 2번씩 DONE. 손 높이 맞춤은 4번 중 1번 (나머지는 손을 못 봐 기본 높이) → 원인 확인 필요.
- **할 일 (사용자 요청)**: 넣어줘를 공구 이름으로 ("드라이버를 1번 칸에 넣어줘") + 칸 내용은 DB → 팀 DB 설계 때 문서(LLM_HANDOFF·FACTORY_INTERFACES)에 정리.
- **C++ ③ 끝 (D76, 바닥 실기 ok)**: approach_node C++, 되돌리기 `robot approach:=approach_node_py`. D77: 멈춰 뒤 이리 와 때 예전 대상으로 잠깐 출발 → 고침(실기 ok). D78: 이리 와 = 한 번만 오기 (도착하면 스스로 멈춤, 실기 전). 다음 ④ 팔 노드.
- **C++ ② 끝 (D75, 실기 3판 3.0초대·멈춰 ok, 기본 `--executor cpp`)**: `mobile_robot_policy_executor` (C++ 실행 노드, gtest 로 파이썬 잡기 루프와 25,619 틱 같음) +
  `ActionChunk.msg`·`PolicyExec.action` + 정책 노드 `--executor cpp` (기본 py 그대로). 실기: 팔 받치고 멈춰·유지부터 → 잡기 판 비교(report ⚙️·🎞️).
- **ACT 빠른 조정 마무리 (D69~D73)**: ROS 스레드 2·GIL 1ms, 켤 때 미리 돌리기 45번(첫 잡기 느림 해결, 3.4초), 멈춰 정상.
  남은 끊김은 **D70 (A): 파이썬 = 추론만 → C++ policy_executor 가 큐·안전·JTC 짧은 궤적** 으로. 구조 근거 D71 (ROBOTIS·LeRobot 코드 비교).
- **C++ ① 끝 (D74)**: wheel_guard C++ + gtest parity, 노트북 빌드·실기(잠금 20 Hz·멈춤·풀림) 확인. 되돌리기 `robot wheel_guard:=wheel_guard_py`.
- **C++ 전환 순서 (D70)**: ① 바퀴 중재 → ② policy_executor + ActionChunk → ③ 다가가기 → ④ 팔 노드 → ⑤ mission(12/16 뒤 가능, 파이썬 mission 호환 유지).
- D65: 데이터·모델을 Hub 로 (공개, 계정 leeswallow): 데이터 `leeswallow/gongubot_grasp`, 모델 `leeswallow/act_grasp_slot1`·`act_grasp_slot2`.
  올리기 `il_hub.py`, 학습 `il_train.sh`(Hub 이름으로), 정책 노드 `--slot1 leeswallow/act_grasp_slot1 --slot2 leeswallow/act_grasp_slot2`.
- D64: 정책 노드 `--debug`(기본, 진단 전부) / `--no-debug`(시연, 안전 동작 같음). 켬·끔 3판씩 비교 → 느림 원인 판단 → 그다음 C++ 전환.
- D62·D63: 팀 문서 `FACTORY_INTERFACES.md`·`VOICE_LLM_DESIGN.md`(최종: 마이크 수신기 5090, 안 2)·`LLM_HANDOFF.md` 팀원에게 전달.
- D61: 놓임새 가설 기각 (넣어줘로 넣은 것도 ACT 가 잡음). ACT 느림 = 잠깐 멈춤(깨어나는 지연이 큼) → 시연용 '가볍게' 옵션 + 켬/끔 비교 예정.
  LLM 팀원용 명세 `docs/LLM_HANDOFF.md`.
- D60: 넣어줘로 좌표로 넣은 드라이버를 ACT 가 두 번 못 잡음(시간 초과 → 좌표로 집음, 설계대로). 가설 = 좌표 자리는 배운 적 없는 장면.
  임무 기록(mission.jsonl)·칸 놓임(slot_put.json)·시작 사진 넣음 → '손으로 놓음 vs 넣어줘로 놓음' 번갈아 잡아 확인.
  끊김 원인 = 추론이 가끔 0.2~0.4초 (GPU·음성·GC 아님) → 추론 안쪽 나눠 재기.
  "칸에 두는 위치 애매" = 문제 없음 (사용자 확인, 잘 놓음).
- D59: 첫 실기 성공(넣어줘 2·가져와줘 2). 잡는 중 0.39초 멈춤 → 원인 기록(⏳), 넣어줘 내밀기 찍어 둔 속도로, 위 카메라 정답 사진 밀림(📐, 경고·기록만).
  열린 질문: 다른 칸에 넣은 뒤 적재표.
- D57: 정책 중 관절 기록(policy_trace) + report 🎞️·📊 '속도 튐' → **칸마다 블렌딩 끔·켬 3판씩 비교해 값 고르기** (2번 칸은 `--blend2 0.01` 로 켬).
- D58: 조립 셀 저장소 비교 → 이름은 팀에 맞춤, 팔 빌려주기·옮기는 방식은 우리 것, parity 시험은 확인 도구로.

## ★ 12-10 아침 바로 볼 것 (12-09 저녁 상태, D38~D55)
- **된 것 (실기)**: 1·2번 칸 정책 잡기(1번 `~/il_models/act_grasp_slot1/060000` 블렌딩 0.01 기본, 2번 `~/il_models/act_grasp/060000`),
  손목 카메라 빈손 판단(`~/il_models/grasp_empty_wrist.jpg`), 되돌려 넣기(쥐었던 자리 + 손목만 일자), 들기 부드럽게, 정책 시작 = 3번보다 0.1 위,
  "이거 N번 칸에 넣어줘" 첫 성공(18:01, hand_give:=false 고정 give). 가져와줘는 사용자 판단 거의 100%.
- **실행**: 터미널 1 `robot dry_run:=true arm_teleop:=true policy_slots:=1,2 hand_give:=false` /
  터미널 2 `il_policy_node.py --slot1 ~/il_models/act_grasp_slot1/060000 --slot2 ~/il_models/act_grasp/060000` (il_ros venv, PYTHONPATH)
- **남은 것 (순서)**:
  1. 넣어줘: 칸에 두는 위치가 살짝 애매 (사용자, 12-10 확인). 받는 타이밍: 팔을 내민 뒤 카메라 켜기 2초 + 노출 기다리기 4초 →
     공구를 먼저 넣어도 6초 뒤 "잡을게요" → 카메라를 팔이 움직이는 동안 미리 켜고(고정 give 일 때), receive 는 노출 기다림을 줄이기 (닮음은 밝기에 덜 민감).
  1-1. (D56, 코드만, 12-10 실기 확인) 넣어줘에서 내밀며 닫았다 열던 것 고침 + home → 7번 바로 + 카메라 미리 켜기·노출 기다림 짧게.
     **home → 7번 직접 이동이 몸·칸에 안 걸리는지 처음 볼 때 "멈춰" 준비.**
  2. 손 건네기(hand_give:=true)·거리 확인은 빅핑키 bringup 필요 (빅핑키 .bashrc 도메인 53, 바퀴 띄우거나 바닥에서 — dry_run 이어도 미션 회전은 바퀴가 돎).
  3. 팀 경계 메시지 정식 타입(factory_msgs) 초안 → **C++ agent 전환** (12-10 사용자 계획). 비교 기준 = il_grasp.jsonl 기록·il_grasp_report.
     12-10 순서(제안): ① 넣어줘 실기 확인(D56)·두는 위치 → ② agent 목록·옮길 순서 브리핑 + 에이전트 교차 검증(사용자 규칙)
     → ③ 정식 메시지 먼저(C++·파이썬이 같이 씀) → ④ agent 를 하나씩 C++ 로, 하나 끝날 때마다 실기(가져와줘·넣어줘)와 기록 비교.
     후보: 작고 테스트가 많은 것부터 (바퀴 중재 mux_core → 팔 노드 arm_core·arm_node → 미션). 정책·음성·인식은 파이썬 *_policy 로 둠(팀 규칙).
  4. 문서: `docs/PORTFOLIO.md`(요약), `docs/PRINCIPLES.md` 18~28장(원리·선택 이유·그림) — 작업마다 갱신.

---

## 0. 작업 규칙 (사용자 요청, 꼭 지킬 것)
- **한국어 존댓말만.** 짧고 직관적으로. 틀리면 사용자가 바로 지적함 → 그대로 받아들임.
- 커밋: `git -c user.name=JunYeoby -c user.email=leeswallow7277@icloud.com commit ...` — **Claude 공동 작성자 줄 넣지 않기.**
- 명령마다 **어디서 실행하는지**: `[노트북] 터미널 N` / `[빅핑키]`(ssh vic1) / 가상환경.
- **robot 이 돌고 있는 터미널에 명령을 치라고 하지 않기** → 빈 터미널을 지정.
- 로봇 안쪽 코드를 바꿨으면 "robot 재시작 필요"라고 말하기.
- **하드웨어 안전 최우선**: home 이 아닌 곳에서 팔 힘 빼지 않기, 부딪힐 수 있는 동작 금지.
- 데이터를 확인하지 않고 단정하지 않기. 큰 설계 변경 전에 브리핑 + **독립 에이전트 2개로 교차 검증**(내 의견 빼고, 선택지 순서 섞어서).
- 사용자 노트북 로그는 연결된 폴더 `~/handover_logs`, `.../mobile_robot_arm/scripts` 에서 직접 읽을 수 있음.
- 사용자 바람: **이론보다 손으로 돌려 보며 빨리 완성**. 단계마다 로봇에서 돌아가는 결과로 끝낼 것.
- 12-08 교훈: 같은 실패 명령을 다시 시키지 말 것(먼저 원인 확인), 증상만 고치지 말고 진짜 원인부터(D32), 사람 동작 최소화.
- **12-09 교훈 (사용자 요청)**: 동작·신호를 바꾸면 넘기기 전에 **그 신호·상태를 읽는 곳을 전부 찾아(grep) 하나씩 확인**하고 결과를 남길 것.
  숫자 기준은 **실제 데이터를 보고** 정할 것 (빈손 48.2 를 고리 잡기에 그대로 써서 잡은 공구를 놓았음, D40).
- **12-09 교훈 2**: 시험 순서를 줄 때 **지금 켜진 프로그램과 쥔 장치(카메라·팔 포트·토픽)를 먼저 따지고, 끄고 정리하는 단계까지** 넣을 것
  (il_cam 을 닫는 단계를 빼서 손 카메라가 못 열림 → 코드 탓으로 오해). 이상한 결과는 짐작 말고 확인 명령(pgrep, fuser, topic info)으로 근거부터.
- 사용자 목표: **로보틱스 기업과 같은 방향으로 짜고, 그 이유(논리)를 설명할 수 있게.** 포트폴리오용으로 결정 이유는 ENGINEERING_LOG 에.

## 1. 지금 상태 (2026-12-09)
| 기능 | 상태 |
|---|---|
| 음성·받쳐줘/됐어·이리 와·가져와(좌표 방식)·멈춰 | 됨 (main) |
| 팔 | ros2_control 기본 (D23~D26) |
| **모방학습 잡기 (ACT)** | **2번 칸: 망치·드라이버·도끼 모두 잘 잡음 (D37)**. **칸마다 따로 정책 (D39)**: 1번 칸 75개만 학습 중 |
| 미션에 모방학습 연결 | **코드 완료 (D40, `feat/il-mission`), 실기 확인 대기** → 아래 '실기 확인표' |
| 지도·Nav2·LLM | 아직 (→ 3-3) |

### 모방학습 현황 (feat/il-ros)
- 공구: 오픈암이 건네는 **망치(hammer)·드라이버(driver)·도끼(axe)**. 커터칼은 안 잡혀서 뺌 (D33). 정책 하나로 3개 모두.
- 데이터: `~/il_data/grasp_ros` (노트북·서버 같음) = **150개** (2번 칸 75 + 1번 칸 75, 공구당 칸마다 25).
  예전 것: `grasp_ros_old`(클러치 전 30개, 안 씀).
- 모델:
  - **`~/il_models/grasp_v1_good`** (노트북) = 첫 학습 6만 스텝, 2번 칸만 학습 → 2번 칸에서 완벽. 1번 칸에선 2번 칸으로 가려 함(안전장치가 멈춤).
  - 두 칸을 섞은 재학습 `act_grasp_1209_1042`(150개)는 **멈춤** (D39, 1만 스텝 저장본만 남음).
  - **1번 칸 학습 중 (12-09 11:45 시작, 15:30~16시쯤 끝)**: 서버 `gpu5090:~/il_outputs/act_grasp_slot1_1209_1144`(이름은 `ls ~/il_outputs` 로 확인), 75~149번만, 6만 스텝, 1만마다 저장.
    진행: `ssh gpu5090 "tail -3 ~/il_outputs/train.log"` (train.log 는 마지막 학습을 가리킴, 학습마다 `<이름>.log`)
    가져오기: `rsync -a --exclude training_state gpu5090:~/il_outputs/<이름>/checkpoints/040000 ~/il_models/slot1_40k/` (4만부터 시험, 다음 6만)
    → 1번 칸 × 세 공구 × 놓임새 5가지 시험 (`il_run_ros.py --slot 1`). 잘 되면 `grasp_slot1_good` 으로 백업.
- 서버: `ssh gpu5090` (계정 team_b, 공용 — 팀원 OpenArm 학습과 GPU 공유), venv `~/venv/il` (LeRobot 0.4.4, torch cu128). 학습 스크립트 `~/il_train.sh` (저장소 `mobile_robot_arm/scripts/il_train.sh` 복사본). **여러 줄 붙여넣기 금지: ssh 접속 뒤 한 줄씩** (`source ~/venv/il/bin/activate` 먼저).

### 모방학습 실행 방법 (노트북)
```bash
# [노트북] 터미널 A (venv 없이) — 팔로워 home 에서
ros2 launch mobile_robot_arm_control il_hw.launch.py      # 리더+팔로워, teleop 설정(속도 상한 없음·팔꿈치 게인 LeRobot 값)
# [노트북] 터미널 B
source ~/venvs/il_ros/bin/activate                         # 파이썬 3.12 + ROS + LeRobot 0.4.4
cd ~/vicpinky_ws/src/vicpinky_voice
export PYTHONPATH=~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm:$PYTHONPATH   # 빌드 없이 il_core 최신
python3 mobile_robot_arm/scripts/il_record_ros.py --tool hammer --slot 1 -n 25     # 녹화 (q = 끝, home 에서 힘 뺌)
python3 mobile_robot_arm/scripts/il_run_ros.py --model ~/il_models/grasp_v1_good --tool hammer --slot 2   # 시험
python3 mobile_robot_arm/scripts/il_record_ros.py --go-home                        # 멈춘 자리 → home
python3 mobile_robot_arm/scripts/il_drop_tool.py --tool cutter                     # 한 공구 녹화만 빼기(백업 남김)
```
- 경로: `~/tray_seq.json` 의 `pick_slot1`·`pick_slot2` (12-09 `pick_driver` → `pick_slot1` 로 이름 바꿈, 백업 `.bak`).
- 핵심 설계 (이유는 ENGINEERING_LOG):
  - 잡기 구간만 학습: 칸 위(경로 3번 점 p3)에서 시작 → 쥐고 1초 뒤 끝. 칸 위까지·건네기는 좌표 (D29)
  - 녹화도 ROS 방식: 리더도 ros2_control(읽기만), 팔로워는 JTC 토픽, 데이터 단위 rad (D30)
  - 따라가기: 45 Hz·한 주기(0.01 s) 궤적 — JTC 가 측정 위치부터 보간해 굼뜨던 것 (D31·D32)
  - 시작: 클러치 + 1.5초에 걸쳐 1:1 로 (튀지 않고 끝까지 내려감) (D34·D35)
  - 안전: 너무 깊음(칸마다 기준, 1번 1.8·2번 1.4배), 칸에서 40단위 넘게 멀어짐, 20초, x 키 → 그 자리 유지 → 열고 위로
- 알려진 하드웨어 문제:
  - **어깨(joint2, ID12) 과부하 빨간불**: 칸 위로 뻗은 채 오래 버티면 생김 → 녹화 사이엔 p2 에서 쉼, 공구 높이 이상 누르지 않기. 복구 = 팔 받치고 터미널 A 끄기 → 12V 뺐다 꽂기(home 에 내려놓고) → 다시 launch.
  - **위 카메라(HCAM01N) 가끔 멈춤/Corrupt JPEG** → USB 뽑았다 다른 포트(본체 직결). 비정상 종료 뒤에 잘 생김.
  - launch 시 `Torque is enabled, cannot proceed` = 힘이 남은 채 재시작 (안전장치) → 12V 뺐다 꽂기.

## 1-1. 실기 확인표: 미션 + 모방학습 (D40, `feat/il-mission`) — 2번 칸 + `~/il_models/act_grasp/060000` (문서의 `grasp_v1_good` 백업은 아직 안 만듦)
안전: 팔은 home 에서 시작. 첫 시도 땐 손을 12V 전원 가까이. 이상하면 "멈춰" (팔은 그 자리 유지). 정책 노드 Ctrl+C 도 됨 (2초 뒤 arm_node 가 거둠, 힘 유지).
1. **[노트북] 빈 터미널 — 받기·빌드** (robot 끈 상태)
   ```bash
   cd ~/vicpinky_ws/src/vicpinky_voice && git fetch origin && git checkout feat/il-mission && git pull
   cd ~/vicpinky_ws && source ~/venvs/mobile_robot/bin/activate
   python -m colcon build --packages-up-to mobile_robot && source install/setup.bash
   ```
2. **같은 터미널 — 경로 점 확인** (팔 안 움직임): 두 칸 모두 점 7개, 쥐기 표시가 5번이어야 함 (6번 = 들어 올린 점, 7번 = 들고 있는 자세)
   ```bash
   python3 -c "import json,os;d=json.load(open(os.path.expanduser('~/tray_seq.json')));[print(k,len(d[k]),'쥐기',[i+1 for i,p in enumerate(d[k]) if p.get('grip')]) for k in ('pick_slot1','pick_slot2')]"
   ```
   다르면 멈추고 알려 주기 (`RESUME`·칸 위 번호가 경로에 맞아야 함).
3. **[빅핑키]** `ros2 launch vicpinky_bringup bringup.launch.xml` (바퀴 없이 보려면 생략하고 4번에 `dry_run:=true`)
4. **[노트북] 터미널 1 — robot** (적재표 `slots: ['driver','hammer']` = 망치는 2번 칸)
   ```bash
   robot arm_teleop:=true policy_slots:=2
   ```
5. **[노트북] 터미널 2 (빈 터미널) — 정책 노드** ("준비됨: 칸 [2]" 나올 때까지)
   ```bash
   source ~/venvs/il_ros/bin/activate && source ~/vicpinky_ws/install/setup.bash
   cd ~/vicpinky_ws/src/vicpinky_voice && export PYTHONPATH=$PWD/mobile_robot_arm:$PYTHONPATH
   python3 mobile_robot_arm/scripts/il_policy_node.py --slot2 ~/il_models/act_grasp/060000
   ```
6. 망치를 2번 칸에 놓고 **"핑키야, 망치 가져와"** → 칸 위 → 정책 잡기(터미널 2 에 `[grasp 2번 칸 hammer] ok`) → 6·7번 → 건네기
7. **당김 감지 다시 확인 (teleop 설정이라 꼭)**: 내밀었을 때 손으로 당겨 놓는지, 안 당겼는데 놓지는 않는지. 이상하면 `pull_probe` 로 `cur_delta` 다시 잼.
8. 안 가져가기(30초) → 쥐었던 자리로 **내려놓기** → 칸 위 → home
9. 잡는 중 "멈춰" → 그 자리 유지 → "됐어" → 정리 (쥐었으면 내려놓기, 빈손이면 열고 칸 위) → home
10. 정책 노드를 끄고(터미널 2 Ctrl+C, 팔은 home) "망치 가져와" → '정책 노드 없음 → 좌표로 집기'
- 1번 칸 모델이 나오면: 정책 노드에 `--slot1 ~/il_models/slot1_40k`, robot 에 `policy_slots:=1,2`.

## 1-2. ROS 도메인 = 53 (12-09, 팀 구조: 50 서버·51 오픈암·52 조립·53 모바일)
- 노트북 `~/.bashrc` 를 52 → **53** 으로 바꿈 (12-09 14:29). 52 는 조립 셀 도메인이라 조립 셀의 `mission_node`·`link_node`·`policy_node` 가 섞여 들어왔음
  → 정책 노드가 남의 `/mission/state` 를 읽고 카메라를 껐다 켬, 추론도 느려졌을 가능성 (D42).
- **빅핑키도 53 으로 바꿔야 함 (아직 52 일 것)**: `[빅핑키] ssh vic1` → `sed -i 's/^export ROS_DOMAIN_ID=52/export ROS_DOMAIN_ID=53/' ~/.bashrc` → `ros2 daemon stop` → 다시 접속 → bringup.
  확인: `[노트북] ros2 topic list | grep -E "odom|scan"`.
- 도메인을 바꾼 뒤엔 열려 있던 터미널을 모두 닫고 새로 열기 (예전 값을 들고 있음).

## 2. 실행 (모방학습 외)

```bash
# [빅핑키] ssh vic1
ros2 launch vicpinky_bringup bringup.launch.xml
# [노트북] 터미널 1 (~/.bashrc 별칭: ros2 run mobile_robot_tools robot)
robot                        # 전부 켜짐 (팔·음성·카메라·이리 와·손 건네기). 바퀴 없이: robot dry_run:=true
# 빌드 (robot 끈 상태, 빈 터미널)
cd ~/vicpinky_ws && source ~/venvs/mobile_robot/bin/activate
python -m colcon build --packages-up-to mobile_robot && source install/setup.bash
# 테스트 (저장소 맨 위, ROS·팔 없이)
python3 -m pytest -q tests        # 157개 (GitHub 에 올리면 CI 가 테스트 + Jazzy 빌드)
```
- 숫자 기록(당김 대기·온도·인식 속도): `~/robot_logs/YYYYMMDD/*.log`, 노드 로그: `~/.ros/log/latest`
- 녹화: `~/handover_logs/<시각>-<작업>/` (video.mp4, frames.csv, wrists.csv)
- 보정: `~/give_grid.json`(손 y ↔ 팔 자세, **dist = 건넴 거리 D**), `~/tray_seq.json`(경로·give_grid·give_limits). 지금 값 = 12-01 손 매핑 + D 1.04 m(어깨 폭으로 추정). 12-02 보정은 `.bak-today`.
- 보정을 다시 할 때: `ros2 run mobile_robot_calibration give_sweep` — 머리·어깨가 화면에 보이는 거리에서, 허리 숙이지 말고 팔만.

## 3. 다음 할 일 (2026-12-09, 사용자가 정한 순서)

### 3-1. 미션에 모방학습 연결 (다음 세션 첫 작업)
"망치 가져와" → 적재표로 칸 찾기 → 칸 위(p3) → **정책으로 잡기**(il_run_ros 의 루프를 함수/노드로) → 위로 빼기 → 경로 7번 → 건네기(기존 손 높이 매핑).
- 실패 처리: 쥠 못 함/안전 멈춤 → 한 번 더 → 좌표 경로(`pick_slot<N>`) → 알림 (SR-20).
- 적재표 `mobile_robot.yaml slots` 를 오픈암 공구(hammer/driver/axe)로 갱신. 공구 판별은 하지 않음(팀 시스템이 앎, D33).
- 정책 실행은 il_ros venv (torch) → 노드 분리 필요. 로봇 없이 짤 수 있는 부분부터.

### 3-2. 팀 아키텍처에 맞춘 큰 재구성 (팀 논의, 12-09) — **먼저 브리핑**
팀에서 기업식 구조로 합치자는 논의가 나옴. 사용자 요청: **이 구조를 보고 "내가 생각하는 것"만 브리핑 → 사용자가 맞는지 확인한 뒤 작업.** (큰 설계 변경이라 독립 에이전트 교차 검증도)
```
final-repo-2/
├── README.md
├── assets/
├── docs/                        # SA, 인터페이스 명세, ERD
├── db/                          # schema.sql, seed.sql, docker-compose.yml (로컬 MySQL)
├── web/                         # UI (ROS 없음)
│   ├── common/
│   ├── monitoring/              # Admin PC 관제 → main_service
│   ├── voice/                   # Admin PC 음성 → AI 서버
│   ├── openarm_hmi/             # → openarm_agent link
│   ├── assembly_hmi/            # → assembly_agent link
│   └── mobile_hmi/              # → mobile_agent link
├── ai_service/                  # 음성 → LLM → 명령 (ROS 밖)
├── factory.repos                # 벤더 드라이버 목록 (vcs import)
└── ros_ws/src/
    ├── factory_msgs/            # [C++] 공용 msg/srv/action
    │   └── bridge/              # 50↔51/52/53 yaml + launch
    ├── main_service/            # [C++] Domain 50, *_manager 단위
    ├── openarm_agent/           # [C++] Domain 51
    ├── openarm_policy/          # [Python]
    ├── assembly_agent/          # [C++] Domain 52
    ├── assembly_policy/         # [Python]
    ├── mobile_agent/            # [C++] Domain 53
    └── mobile_policy/           # [Python]
```
읽은 요점(브리핑 때 확인할 것): 로봇마다 DDS Domain 분리(50 중앙, 51 오픈암, 52 조립, 53 모바일) + domain bridge, 공용 메시지 패키지(factory_msgs), **실시간·상태머신·하드웨어 쪽 agent 는 C++ / 학습 정책은 Python** 분리, 음성·LLM·UI·DB 는 ROS 밖. 우리 모듈 → `mobile_agent`(C++: 미션 상태머신·팔/바퀴 제어·안전) + `mobile_policy`(Python: ACT 잡기, 사람·손 인식?). 지금 JSON 글자 토픽(23곳) → factory_msgs 타입 메시지/액션으로.
열린 질문: 인식(mediapipe)·음성은 어디로? C++ 로 옮길 범위(전부 vs 상태머신·안전만)? 기존 Python 노드 재사용? 벤더(vicpinky_bringup, open_manipulator, dynamixel_hardware_interface 패치) 는 factory.repos 로.

### 3-3. 학원 지도 → Nav2 → LLM
- 빅핑키 SLAM: 먼저 `[빅핑키] ros2 pkg list | grep -i -E "vicpinky|nav2_bringup|slam|cartographer"` 결과 확인.
- 장소 저장 도구, `command_node.do_go` 의 Nav2 NavigateToPose (지금 TODO). 바퀴는 twist_mux nav 입력(10).
- LLM 의도 파싱 확인: `ollama list` 결과 필요.

### 3-4. 정리
- `feat/il-ros` → main 합치기 (재학습 결과 확인 뒤).
- `slots`·문서의 스패너 흔적 정리. 녹화 데이터·모델 백업 위치 정하기.

<details><summary>예전 순서 기록 (12-02)</summary>

사용자 결정: **ROS 표준 패키지로 바꾸고, 정갈한 모듈로 다듬은 뒤, 모방학습 결과를 낸다.** 팀원들이 이 모듈을 토대로 자기 것을 진행할 수 있게.

1. **바퀴 중재 → twist_mux** (작음) — **코드 완료, 브랜치 `feat/twist-mux`, 실기 확인 대기** (아래 실기 순서)
   - 실기 순서(바퀴를 띄우거나 앞이 빈 곳에서): ① `sudo apt install ros-jazzy-twist-mux` ② 빌드 후 robot ③ 콘솔에 `/cmd_vel 보내는 노드` 경고 없는지 ④ "이리 와"로 바퀴 움직임 ⑤ 움직이는 중 "멈춰" → 바로 섬 ⑥ "가져와줘" 몸 돌리기·거리 맞추기 ⑦ (선택) 빈 터미널에서 `pkill -f wheel_guard` → 0.5초 안에 바퀴 막힘
   - (12-02 바뀜) 표준 twist_mux + wheel_guard. 입력: teleop 100 / mission 80 / follow 50 / nav 10 / brake 255. 잠금: 멈춤(전부), 팔 움직임(전부), 팔 작업 중(follow·nav만). 결정 기록 17.
   - twist_mux 로: 잠금은 std_msgs/Bool 토픽 + 우선순위(멈춤 255, 팔 움직임 255, 팔 작업 60). /arm/state → Bool 잠금 바꾸는 작은 노드 필요. 막힘 알림(누가 누구 때문에)은 유지할 방법 찾기.
   - **알려진 약점(꼭 고칠 것)**: 지금 mux 는 팔 상태가 2초 끊기면 잠금을 풂(위험 쪽). twist_mux 잠금은 timeout 이 있으면 보내는 쪽이 죽을 때 잠금이 걸림(안전 쪽).
   - 교차 검증 후 진행, 실기 확인.
2. **저장소 정리** (동작 변화 없음) — **완료 2026-12-02, 브랜치 `refactor/mobile-robot-names` (twist_mux 포함), 실기 확인 대기**
   - 저장소 `gongubot_mobile_robot`, 패키지 `mobile_robot_*` (구조는 README). `vicpinky_bringup`·`~/vicpinky_ws`·노트북 폴더 이름은 그대로.
   - 나눔: common(geometry·scan_reader·handover·diag) / approach(=follow, 토픽 `/follow/*` 은 그대로) / calibration / tools / mission(임무만) / `mobile_robot` 묶음.
   - 조정값 → `mobile_robot_bringup/config/mobile_robot.yaml` (`robot take_timeout:=` 대신 yaml, 빌드 없이: `params_file:=`). 바퀴 숫자는 `mobile_robot_safety/config/twist_mux.yaml`.
   - scripts/, docs/(HANDOFF_voice, IL_PLAN), hand_raise_demo, LICENSE, CI, .gitignore.
   - 별칭: `ros2 run mobile_robot_tools robot`. 옛 build/install(`vicpinky_*`, `mobile_robot_follow`, 옛 mission) 지우고 다시 빌드.
   - **남은 것 (동작이 바뀌어 따로)**: 보정값 이력 보관(시각별 저장 + 현재 링크), msg·action(HandFrame·RobotEvent·Fetch, JSON 글자 토픽 23곳), `mobile_robot_description`(팔·카메라 장착 위치만, 몸체 TF 는 빅핑키가 냄 → 3번과 같이).
   - 작업 방식: 기능 브랜치 → 테스트 → main, 중요한 시점 태그.
2-1. **카메라 두 대 + 다시 찾기** — 코드 완료, 브랜치 `feat/two-cameras` (위 둘 포함), **실기 확인 대기** (결정 기록 20)
   - 실기 순서: 켤 때 '앞 카메라' ✅ → 이리 와(먼 거리에서 손 들기) → 가져와줘: 1 m 에서 그냥 서 있기(→ '한 걸음 뒤로'), 아래팔만 위로 내밀기, 옆으로 비켜 서기(→ 둘러보기), 아무도 없기(→ 제자리에 넣기)
   - **12-02 14:06 실기**: 이리 와는 앞 카메라로 정상(1.37 → 1.04 m). 가져와줘 2번 실패 = 손 카메라 노드가 `/dev/robot_cam` 을 못 열고 죽음(by-id 목록에도 Lenovo 없음 → USB 빠짐/인식 안 됨 추정). 손 카메라 없이 '한 걸음 뒤로'만 반복한 건 고침(집기 전에 멈춤). **다음: Lenovo 연결 확인부터** (`ls -l /dev/robot_cam /dev/v4l/by-id/`).
   - **12-04 카메라 이름으로 찾기** (결정 기록 21): 경로·udev 설치 없이 `Integrated Camera`, `Lenovo FHD Webcam` 이름으로 엶. 켤 때 로그 `카메라 열림: /dev/videoN "…"` 확인. 못 찾으면 '찾은 카메라' 목록이 나옴.
   - **열린 문제: 끄는 중 살짝 움직임** — robot(Ctrl+C) 끈 뒤 빅핑키 bringup 을 끌 때 바퀴가 살짝 움직임. 노트북 노드는 모두 정상 종료(앞 카메라 노드만 끝날 때 `terminate called…` 비정상 종료). bringup 이 꺼지면 ROS 명령으로는 바퀴를 못 돌리므로 **빅핑키 쪽(모터 드라이버가 꺼지며 생기는 움직임)** 을 먼저 의심. 확인: robot 끈 뒤 `ros2 topic info /cmd_vel`(발행자 0 이어야), `ros2 node list` 에 남은 노드 없나 → 그 상태에서 bringup 끄기 → 그래도 움직이면 빅핑키 bringup 종료 처리(정지 명령·토크) 확인.
   - 숫자 파일: 앞 카메라 `perception_front.log`, 손 카메라 `perception.log` (쉬는 중이면 '(쉬는 중)')
3. **팔 → ros2_control** (큼, **별도 브랜치**, main 은 시연용으로 유지)
   - 로보티즈 open_manipulator(jazzy)가 OMX-F 지원, 드라이버 dynamixel_hardware_interface.
   - 지금 팔 서버(`mobile_robot_arm/scripts/arm_server.py`, LeRobot venv `~/venv/il` 파이썬 3.10, 소켓 127.0.0.1:5577, JSON)가 하는 일을 빠짐없이 옮길 것: 경로 재생(run/reverse/start), 한 번 옮기기(qs), open_here, 그리퍼 전류(쥐기 600 → 버티기 350 mA), 관절 전류 읽기(당김 감지), 범위 밖·한 바퀴 회전 거부, 부딪힘 감지, **꺼질 때 home 이 아니면 힘 유지**.
   - **먼저 확인**: 표준 드라이버가 꺼질 때 토크를 어떻게 하는지(팔 떨어짐 위험) → 확인 전엔 팔 안 움직임. LeRobot 0.4.4 가 파이썬 3.12 에서 도는지(되면 가상환경 하나로).
   - 효과: 평소 동작에 LeRobot·il venv·소켓이 필요 없어짐. 모방학습은 ROS 토픽으로 연결(로보티즈 Physical AI Tools 방식).
3-1. **팔 경계(±100 뒤집힘)를 캘리브레이션으로 근본 해결** — **12-07 결론: 모터에 쓰지 않음** (ENGINEERING_LOG D11). 읽어 보니 pan 만 문제, 오프셋은 이음매를 못 옮기고 LeRobot 이 덮어씀 → 지금 방어 유지. 진짜 해결은 pan 혼 다시 끼우기(기구) 또는 ros2_control 때. 아래는 조사 기록
   - 지금: D10 의 임시 방어(저장 자세 97.0 정리, 한 바퀴 이동 거부, 관절 ±98.5)만 있음. D11 은 "기준값 옮기기는 안 됨"으로 버렸는데 **근거 재확인 필요**.
   - 찾은 것: 다이나믹셀 `현재 위치 = 실제 위치 + Homing Offset`(모터 레지스터에 쓰면 보고 값 자체가 옮겨짐) → D11 의 '화면 값만 바뀜'은 파일만 고친 경우일 수 있음. 단 위치 제어 모드는 유효 범위 밖 오프셋을 무시. LeRobot 표준 캘리브레이션 = 가운데 자세 → homing offset, 끝까지 돌리기 → range_min/max (우리 파일: 오프셋 0, 범위 0~4095 = 경계 버그의 전형). 모터 Min/Max Position Limit 로 한 층 더 막기 가능.
   - 순서: ① **읽기만**: 팔 home 에서 모터 Homing_Offset·Min/Max Position Limit·Operating Mode 읽어 기록 (`mobile_robot_arm/scripts/motor_info.py`, 2026-12-07. LeRobot connect 는 연결마다 힘을 빼고 모드를 다시 써서 안 씀. OMX 는 확장 위치 모드 → 위치 한계 레지스터는 안 쓰임, 전원 켤 때 한 바퀴 안으로 다시 잡히는 '이음매'가 ±100 경계) ② 교차 검증(파일만 vs 모터까지, 저장 경로 `tray_seq.json`·`give_grid.json` 숫자 옮기는 법) ③ 바꾸기 ④ 임시 방어는 **그대로 유지**(여러 층).
   - 위험: EEPROM 변경 → 기존 경로 숫자가 전부 어긋날 수 있음. 바꾸기 전 백업, 처음 움직일 땐 저속·home 근처에서.
3-2. **팀원용 문서** — 완료 2026-12-07: `docs/TEAM_GUIDE.md`(모듈 틀·안전 규칙·팀 합의 제안), `docs/INTERFACES.md`(토픽·서비스 전체 + 안정 등급, `tests/test_interfaces_doc.py` 가 코드와 대조). 팀 합의 대기: 네임스페이스(우리 코드의 절대 이름 → 상대 이름 작업 필요), `/robot/status`, 공용 메시지 패키지.
3-3. **ros2_control 전환** — **완료 12-07, main 기본값** (D25 실기 통과, D26 정면 건네기). 이전 기록: (D23, `feat/ros2-control`, `mobile_robot_arm_control/README.md` 단계표). 0~3단계 실기 통과(읽기·힘·Ctrl+C 힘 유지·움직이기), 4단계(arm_node·/arm/run 액션) 구현 → `robot arm_backend:=ros2_control` 실기 대기 (D24).
4. **모방학습** → 결과 내기 (계획: `docs/IL_PLAN.md`, 그리퍼는 열기/쥐기 두 값, 정책은 pick 구간만)


</details>

## 4. 남은 문제·관찰
- 손이 화면 맨 위(v=10~30)에 걸리면 높이가 부정확 (12-07 부터 다시 맞춤은 없음 → 사람이 맞춤).
- 당김 여유: 12-07 가장 약한 당김이 전류 29 (기준 25). 잘못 놓거나 못 놓으면 `cur_delta` 재측정(`pull_probe`).
- 손 카메라 인식이 1.7~7장/s 로 느려지는 경고 (노트북 부하). 손 한 번 보기는 3장/s 까지 시험으로 확인.
- 보정은 서는 거리에 민감: 멀면 숙이고(1.08 m), 가까우면 손이 화면 밖. 어깨 기준 높이로 저장하는 방식이 근본 해결 후보(교차 검증 필요).
- Lenovo 카메라 시야각 미측정(70° 가정), 스패너 경로 미교시, 지도·Nav2 없음, 팀 통합(`/robot/status`) 없음.
- 구조 메모: 임무 요청·손목 좌표·사건이 JSON 글자 토픽(23곳) → 나중에 타입 메시지 + 가져와줘 Action.

## 5. 핵심 파일
| 파일 | 역할 |
|---|---|
| `mobile_robot_mission/fetch_mission.py` | 가져와줘 상태 머신 (가짜 io 로 테스트) |
| `mobile_robot_mission/mission_node.py` | 임무 노드: 팔 클라이언트, 당김 감지, 돌기·거리 맞추기(steer), 다가가기 끄기 |
| `mobile_robot_common/handover.py`, `geometry.py`, `scan_reader.py`, `diag.py` | 내민 손·높이 매핑, 건넴 거리 공용 계산, 라이다, 숫자 파일 로그 |
| `mobile_robot_approach/approach_node.py`, `smooth.py` | 이리 와 |
| `mobile_robot_safety/config/twist_mux.yaml`, `wheel_guard.py`, `mux_core.py` | 바퀴 중재 (표준 twist_mux + 잠금·브레이크·알림) |
| `mobile_robot_arm/scripts/arm_server.py`, `mobile_robot_arm/arm_bridge.py` | 팔 서버(LeRobot), ROS 다리 |
| `mobile_robot_perception/raised_hand_node.py`, `camera.py` | 카메라·자세 인식 |
| `mobile_robot_bringup/launch/robot.launch.xml`, `config/mobile_robot.yaml` | 전체 실행, 조정값 |
| `mobile_robot_tools/event_console.py`, `robot_cli.py`, `handover_recorder.py` | 터미널 사건·준비 점검, robot 명령, 녹화 |
| `mobile_robot_calibration/give_setup.py`, `give_sweep.py`, `reach_measure.py`, `pull_probe.py` | 보정·측정 |
| `mobile_robot_arm/scripts/il_record_ros.py`, `il_run_ros.py`, `il_common.py`, `il_drop_tool.py`, `il_train.sh` | 모방학습 녹화·시험·카메라·데이터 정리·학습 |
| `mobile_robot_arm/mobile_robot_arm/il_core.py` (+ `tests/test_il_core.py`) | 모방학습 순수 계산 (클러치·깊이·속도 제한) |
| `mobile_robot_arm_control/launch/il_hw.launch.py`, `urdf/leader_arm.urdf.xacro` | 리더+팔로워 ros2_control (teleop 설정) |
