# 공구봇 모바일 로봇 별칭 (12-19)

파일: `scripts/gongubot_aliases.sh` (팔 별칭은 그 안에서 `scripts/arm_aliases.sh` 를 불러옴).
노트북 `~/.bashrc` 에는 ROS 환경 줄 아래에 한 줄만 둡니다.

```
source ~/vicpinky_ws/src/vicpinky_voice/scripts/gongubot_aliases.sh
```

ROS 환경 (`~/.bashrc` 에 그대로): `ROS_DOMAIN_ID=53` (50 서버 · 51 오픈암 · 52 조립 · 53 모바일), `ROS_STATIC_PEERS=192.168.0.185`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, jazzy · pinky · vicpinky_ws setup.

| 묶음 | 별칭 | 하는 일 |
|---|---|---|
| 노드 | `robot <인자>` | 노트북 쪽 노드 전부 (launch 인자 그대로) |
| | `robot_arm` | 바퀴 없이 팔만 · 정책 칸 1,2,3 · 팔 속도 1.0 |
| | `gongubot` | 예전 팀 실행 (도킹+Nav2+말하기+link, 미션 없음) |
| 팀 시험 | `sys_up` | `robot_arm` + 메인 연결 (link) |
| | `sys_watch` / `sys_state` | `/mobile/task/event` / `/mobile/state` 보기 |
| | `sys_take <공구> [칸]` / `sys_confirm` | 메인 대신 `take_from_tray` / `confirm` 보내기 |
| 주행 | `bu` (vic1) | 라이다·바퀴 bringup |
| | `nup b\|a\|c\|v` / `ndown` | 도킹+Nav2 켜기 / 끄기 (아래캠은 이름으로 찾음) |
| | `gar <자리> [true]` | 한 자리로 (true = 도킹 건너뜀) |
| | `gseq <자리> ...` | 여러 자리 차례로 |
| | `ga <자리>` | go_area 직접 보내기 |
| 팔 | `arm_help` | 팔 별칭 전체 (`arm_check`, `arm_grip`, `arm_rec`, `arm_policy`, `arm_take` …) |

## vic1 (빅핑키 본체, `ssh vic1`)
vic1 `~/.bashrc` (12-19 확인): jazzy · `~/vicpinky_ws` setup, `ROS_DOMAIN_ID=53`, 별칭은 하나뿐.

| 별칭 | 하는 일 |
|---|---|
| `bu` | `ros2 launch vicpinky_bringup bringup.launch.xml` (라이다 · 바퀴 · TF). 주행 시험 때만 켬, 팔 시험엔 필요 없음 |

## 팀 시퀀스 시험 (오픈암 건넴 → 정책으로 잡기 → 메인 트레이 정리 → slot1)
1. 터미널 1 `sys_up`
2. 터미널 2 `arm_exec`
3. 터미널 3 `arm_policy` (`✅ 정책 노드 준비됨` 까지)
4. 메인: `take_from_tray` → 모바일 `WAITING` → 트레이 치우기 → `confirm` → `SUCCEEDED`
