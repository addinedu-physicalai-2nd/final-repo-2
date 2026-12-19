# 공구봇 전체 흐름과 모바일 로봇의 자리 (12-19)

팀 저장소(addinedu-physicalai-2nd/final-repo-2) `main` 의 `ai_service` · `main_service` · `factory_interfaces` 와 모바일 코드를 맞춰 본 것.

## 한 장으로
```
[5090, ROS_DOMAIN_ID 50]
 MATA 무선 마이크 → ai_service (Whisper → 호출어 "핑키야" → 규칙 / LLM) ──HTTP POST :8090/voice_intent──┐
                                                                                                    ▼
 main_service: 작업 계획(JobManager) · MySQL 기록 · 관제 UI http://<5090>:8090 · 칸 장부(/api/state slots)
   │ domain_bridge (5090 에서만)
   ├─ /mobile/task/command  (TaskCommand)  50 → 53 ─▶ [노트북 53] mobile_robot_link → 미션 / 팔 / go_area / 이리 와
   ├─ /robot/say            (String)       50 → 53 ─▶ tts_node (노트북 스피커)
   ├─ /openarm/task/command                50 → 51 ─▶ 오픈암
   └─ /assembly/task/command               50 → 52 ─▶ 조립 셀
 보고: /mobile/task/event · /mobile/state (· /mobile/slots) 53 → 50
```
- **듣기는 5090 만.** 노트북은 마이크를 안 씀 (12-19 노트북 stt·command_node 지움). 말하기(tts)는 노트북.
- 메인은 ROS 로 모바일 안쪽 토픽(`/mission/*`, `/arm/*`)을 직접 건드리지 않음. 오직 TaskCommand → link.
- 현장 화면(HMI)도 같은 길: 버튼 → `/mobile/task/command` (job_id `HMI`) → link.

## 메인 → 모바일 명령 (factory_interfaces README 표와 같음)
| type | 값 | 모바일이 하는 일 | 끝 |
|---|---|---|---|
| `go_area` | `area` assembly · openarm(홈) · workspace | Nav2 이동 (+ 조립대·오픈암은 도킹) | 도착·도킹 SUCCEEDED |
| `take_from_tray` | `tool`, `slot`(1) | 오픈암 트레이(3번 칸)에서 정책으로 집어 최고점에서 들고 기다림 → RUNNING message `WAIT_CLEAR` + ModuleState WAITING → `confirm` 받으면 1번 칸에 넣음 | SUCCEEDED (confirm 120 s 없으면 트레이에 도로 놓고 FAILED) |
| `fetch_tool` | `tool`, `slot` | 사람 앞에서 칸의 공구를 들어 줌 | 사람이 가져가면 |
| `store_tool` | `tool` / `slot` | 받아서 칸에 넣기 | |
| `move_to_aux` | `tool`, `slot`(2) | 1번 칸 → 2번 칸 (반납 준비) | |
| `support_tray` | — | 트레이 받치기 (사람이 '됐어' 로 끝) | |
| `come_to_person` | — | 손 든 사람에게 다가가기 | |
| `confirm` | — | 지금 기다림을 끝냄 (트레이 치움 · 가져감 · 받침 끝) | |
| `arm_home` | — | 멈춘 작업 정리 → 팔 home | |
| `cancel` | `target_task_id` | 바퀴 잠금 · 팔 멈춤 · 임무 취소 | CANCELED |

공구 가져오기 계획 (main): `openarm pick_tool ∥ mobile go_area(openarm)` → `mobile take_from_tray` (WAIT_CLEAR 에 main 이 `openarm tray_home`, 끝나면 `mobile confirm`) → `mobile come_to_person` → `mobile fetch_tool`.
주차 시험 `mobile_parked:=true` (main 런치 인자): 모바일 이동 없이 트레이 받기까지만. **12-19 14:29 실기 성공** (WAIT_CLEAR → confirm → 1번 칸 → SUCCEEDED).

## 칸 (1 = 가운데 주슬롯, OMX / 2 = 바깥 보조슬롯, 오픈암 오른팔이 집음)
- 장부는 **main_service** 가 가짐 (성공한 명령으로 맞춤, DB 기록). 모바일 현장 화면 '상판' 은 `GET <MAIN_URL>/api/state` 의 `slots` 를 그대로 보여 줌.
- 모바일 `/mobile/slots` (MobileSlotState) 는 아직 안 보냄 → main 은 명령 결과로 맞춘 장부를 씀.

## 모바일 쪽에서 쓰는 것 · 뺀 것
| 코드 | 상태 |
|---|---|
| link · 미션 · 팔(arm_node) · 정책 실행기 · 정책 노드 · go_area · 도킹 · wheel_guard · twist_mux · 이리 와 · HMI · tts | 씀 (`mobile_up` 이 다 켬) |
| `stt_node` · `stt_core` · `command_node` · `command_rules` · `voice.launch` · `stt.launch` | 12-19 지움 (듣기·해석은 5090. `command_rules` 는 `ai_service/rules.py` 로 옮겨 감) |
| `team.launch.xml` · `team_up.sh` (별칭 gongubot) | 12-19 지움 (미션이 없어 메인 명령 대부분을 못 함) |
| 켤 때 멈춤 잠금 풀기 | 예전 command_node 가 함 → `robot.launch`·`docking.launch` 의 `stop_lock_release` (한 번만, 그 뒤는 link) |

## 켜기 (모바일)
`docs/ALIASES.md`: vic1 `bu` · 노트북 `mobile_check && mobile_up` · `mobile_watch`.
