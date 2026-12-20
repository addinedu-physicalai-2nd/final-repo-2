# 모바일 로봇 명령 (12-19)

평소(영상·발표)는 **`mobile_` 8개 + vic1 `bu`** 만 씁니다. `mobile_help` 로 목록.

```
# 노트북 ~/.bashrc (ROS 환경 줄 아래 한 줄)
source ~/vicpinky_ws/src/vicpinky_voice/scripts/mobile_aliases.sh
```

| 명령 | 하는 일 |
|---|---|
| `bu` (vic1) | 라이다·바퀴 (`ros2 launch vicpinky_bringup bringup.launch.xml`). 주차 시험이면 안 켬 |
| `mobile_check` | USB 4개(팔로워·아래·위·손목 카메라) · vic1 · 메인 서버 · (켜져 있으면) 노드·`/cmd_vel` 보내는 노드 — 읽기만 |
| `mobile_up` | 전부 켜기: 팔·미션·메인 연결(link)·현장 화면·말하기·이리 와 + 도킹(아래 카메라 이름으로) + Nav2(Smac+RPP, 문 통과) + 정책 실행기 + 정책 노드(1·2번 칸, 3번 칸 망치·도끼·드라이버). 화면엔 사건만, 기록은 `~/robot_logs/<날짜>/mobile_<시각>/`. **Ctrl+C = 끄기**. RViz 는 기본 끔(`mobile_up rviz` 로 켬). `mobile_up lite` = 부품 나르기만 (이리 와·정책 노드 끔, 노트북 가볍게) |
| `mobile_down` | 끄기 (정책 → 실행기 → Nav2 → 도킹 → robot) + 터미널을 닫아도 남은 노드까지 정리. 팔은 home 에서 |
| `mobile_watch` | 메인 ↔ 모바일 신호를 사람 말로 (명령 ▶, 진행 ·, 성공 ✔, 실패 ✖, 상태) — 보기만 |
| `mobile_gui` | 현장 화면 `http://localhost:8090` (mobile_up 이 이미 켬. 따로 볼 때만) |
| `mobile_stop` | 비상 멈춤: 바퀴 잠금 + 팔·임무 그 자리에 |
| `mobile_home` | 비상 정리: 잠금 풀고 하던 임무 정리 → 공구 제자리 → 팔 home |

메인 서버 주소(`MAIN_URL`, 화면 '상판' 칸을 메인 장부에서 읽음)는 `mobile_aliases.sh` 맨 위.

## 쓰는 법
| 터미널 | 명령 |
|---|---|
| 1 (vic1) | `bu` (주차 시험이면 안 켬) |
| 2 | `mobile_check && mobile_up` |
| 3 | `mobile_watch` |

## 개발용 (평소엔 안 불러옴)
`source ~/vicpinky_ws/src/vicpinky_voice/scripts/dev_aliases.sh`
- 노드 따로: `robot <인자>`, `robot_arm` (바퀴 없이 팔·미션·link)
- 메인 없이 시험: `sys_take <공구> [칸]`, `sys_confirm`
- 주행 디버그 (노트북 `nav_dbg/`): `nup b|a|c|v`, `ndown`, `gar <자리> [true]`, `gseq <자리>...`, `ga <자리>` — mobile_up 과 같이 켜지 말 것
- 팔 (`arm_help`): `arm_check` `arm_teleop` `arm_grip` `arm_cam` `arm_list` `arm_teach` `arm_go` `arm_play` `arm_off` `arm_hw` `arm_rec` `arm_rec_test` `arm_run` `arm_home` `arm_exec` `arm_policy` `arm_move` `arm_take` `arm_confirm` `arm_stop`

## 없앤 것 (12-19)
`gongubot`·`team_up.sh`·`team.launch.xml` (미션이 없어 메인 명령 대부분을 못 함 → `mobile_up`), `sys_up`·`sys_watch`·`sys_state`·`g_help` (→ `mobile_*`), `gongubot_aliases.sh` (→ `mobile_aliases.sh` + `dev_aliases.sh`)
