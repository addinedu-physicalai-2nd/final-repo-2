# HANDOFF — OMX 가 오픈암 트레이에서 공구 받기 (12-19, JunYeoby)

> 합치는 사람·AI 용 한 장. "무엇이 되고 / 어디 있고 / 어떻게 부르고 / 무엇이 남았나".
> 자세한 이유는 `docs/ENGINEERING_LOG.md`, 모방학습 규칙은 `docs/IL_PLAN.md`.

## 1. 장면
공구는 **3개만**: 망치 `hammer` · 도끼 `axe` · 드라이버 `driver` (커터칼은 12-19 뺌).
오픈암(조립 셀)이 공구를 파란 트레이에 담아 **고정 자세로** 들고 있음 → 핑키는 openarm 자리에 도킹해 있음 →
OMX 가 트레이에서 공구를 **ACT 정책으로 잡아 듦** → (메인이 오픈암에 "트레이 치워") → OMX 가 공구를 **1번 칸**에 내려놓음.

## 2. 지금 되는 것 (실기 확인)
| 무엇 | 상태 | 어디 |
|---|---|---|
| 원점 → openarm 도킹 (`go_area openarm`) | 12-18 도착 3 cm, 도킹 2 cm 안 | `mobile_robot_navigation` go_area_server (pre 에서 amcl 맞춘 뒤 줄 따라 접근) |
| 오픈암 트레이(=**3번 칸**) 위로 가는 경로 | 3점 (home · 최고점 · 트레이 위 p3) | `mobile_robot_arm/config/tray_seq.json` 의 `pick_slot3` |
| 트레이에서 망치 잡기 (ACT) | **실기 3/3** | Hub `leeswallow/act_grasp_slot3` (에피소드 150~164, 6만 스텝) |
| 트레이에서 도끼 잡기 | **실기 3/3** | Hub `leeswallow/act_grasp_slot3_axe` = **망치 정책과 같은 가중치** (도끼가 망치 정책으로 잡혀 재사용, 모델 카드에 명시) |
| 트레이에서 드라이버 잡기 | 학습 끝 · Hub 올림 (12-19 16:00), 실기 확인 전 | 에피소드 165~179 따로 학습 60k → `leeswallow/act_grasp_slot3_driver` (노트북 `~/il_models/act_grasp_slot3_driver/060000`) |
| 쥔 뒤 **최고점(경로 2번 점)에서 들고 기다리기** | 실기 확인 (12-19) | `il_run_ros.py --hold-high` — 오픈암이 트레이를 빼는 동안 공구가 안 걸리게 |
| 1번 칸 → 2번 칸 옮기기 (`move`) | 실기 2/2 (12-18) | `mobile_robot_mission` move, link `move_to_aux` |
| **트레이에서 받아 1번 칸에 넣기 (`take`, 신호 포함)** | **실기 1/1 (12-19)**, 팔 속도 `arm_speed:=1.0` | link `take_from_tray` → mission `TakeMission` |

데이터: Hub `leeswallow/gongubot_grasp` (180 에피소드: 2번 칸 0~74, 1번 칸 75~149, **3번 칸 망치 150~164, 드라이버 165~179**).

### 정책 고르기 (12-19)
- 1·2번 칸: **칸별 정책 하나** (그 칸 75개, 공구 섞어 학습 → 한 정책이 세 공구를 잡음, D39). 건네주기는 1번 칸만 씀.
- 3번 칸(오픈암 트레이): **칸 + 공구 → 정책**. `il_policy_node.py --slot3-hammer … --slot3-axe … --slot3-driver …`
  (공구 전용이 없으면 `--slot3` 공용). 로그에 `3번 칸 · 도끼 → 정책 <이름>` 이 찍힘.

## 3. 손으로 돌려 보기 (노트북, `source scripts/arm_aliases.sh` 뒤 `arm_help`)
- 잡기 시험: 터미널 A `arm_hw` → 터미널 B `arm_run leeswallow/act_grasp_slot3 hammer 3` (x = 멈춤)
- 경로 보기: `arm_play pick_slot3` (기본 1.5배)
- 녹화 더 쌓기: `arm_rec hammer 3 15` → `il_hub.py dataset …` → 서버 `bash ~/il_train.sh full 60000 150-164 slot3`
  (서버 HF 토큰은 읽기 전용 → 모델은 서버에서 노트북으로 rsync 뒤 노트북에서 `il_hub.py model …` 로 올림)

## 4. 메인과 주고받는 신호 (12-19 구현 완료 — 이름·순서는 형 쪽과 최종 확인)
기존 link 규칙(`mobile_robot_link/README.md`)대로 **TaskCommand 하나 + 기존 WAITING/confirm**. 코드: link `take_from_tray`, 미션 `TakeMission`(`take`), 테스트 `test_take_mission`·`test_link_core`:

| 순서 | 누가 | 메시지 (제안) | 모바일 안쪽 |
|---|---|---|---|
| 1 | 메인 → 모바일 | `TaskCommand{type:"take_from_tray", tool:"hammer", slot:1}` | `/mission/request {"cmd":"take","tool":…,"from":3,"to":1}` |
| 2 | 모바일 | `/mobile/state = WAITING` + TaskEvent RUNNING "잡고 들고 있음" | 정책 `/policy/run`(3번 칸, tool) → 쥐고 p3 높이로 듦 → **최고점(2번 점)으로 올라가 들고 기다림** (`--hold-high` 와 같은 동작) |
| 3 | 메인 → 오픈암 | (오픈암 쪽) 트레이 치우기 | — |
| 4 | 메인 → 모바일 | `TaskCommand{type:"confirm"}` (= 트레이 치웠음) | 1번 칸 나르는 자세(`pick_slot1` 7번 점)로 천천히 → 그 경로 거꾸로 = 칸 위 → 열기 → home (`move` 와 같은 넣기) |
| 5 | 모바일 → 메인 | TaskEvent SUCCEEDED / 실패 FAILED / 취소 CANCELED | |

- confirm 이 `take_wait`(기본 120초) 안에 안 오면: 트레이 위로 돌아가 정책 place(쥐었던 자리) → home → FAILED (오래 들면 어깨 과부하).
- 들고 기다리는 중 `cancel` → STOPPED, 그 뒤 `confirm`(됐어) = 1번 칸에 좌표로 넣기. 트레이에서 잡는 중 멈춤 → 트레이에 정책 place.
- 손으로 시험 (메인 없이): 터미널 1 `robot_arm policy_slots:=1,2,3` · 2 `arm_exec` · 3 `arm_policy` · 4 `arm_take hammer` → (들고 기다림) → `arm_confirm`
- 미션 쪽은 3번 칸이 정책 칸이어야 받음 (`policy_slots` 에 3), 정책 노드는 3점 경로(p4 없음)도 됨 (깊이 자르기 없음, 위로 빼기 = 칸 위 높이).
- 취소(`cancel`)가 오면: 들고 있는 채로 멈춤 → 사람이 받은 뒤 `arm_home` (기존 멈춤 규칙과 같음).

## 5. 남은 것
1. ~~p4~~ → 필요 없음 (12-19: 정책 노드·녹화·시험 모두 3점 경로 지원, 깊이 자르기만 꺼짐).
2. ~~임무 `take`·link `take_from_tray`~~ → 12-19 **실기 확인** (13:00, 망치: 잡기 ok → 최고점 WAIT_CLEAR → confirm → 1번 칸 넣기 → home, 46초). 메인(link `TaskCommand`) 으로 보내는 시험은 합칠 때.
3. ~~정책 노드에 3번 칸 모델~~ → 12-19 완료 (`--slot3-hammer/axe/driver`). 남은 것: 미션·link 가 3번 칸을 부를 때 `robot policy_slots:=1,2,3`.
   드라이버: 12-19 16:00 학습 끝 → 노트북으로 가져와 Hub 에 올림. `mobile_up`·`arm_policy` 는 `~/il_models/act_grasp_slot3_driver/060000` 이 있으면 `--slot3-driver` 를 자동으로 넣음 (켤 때 '3번 칸 드라이버 모델 읽는 중').
4. 오늘 로그·결정은 `docs/ENGINEERING_LOG.md` 에 아직 안 적음 (12-18 door 좌표 D173, 조립대 카메라 12° 틀어짐·다시 가르치기 min_mid, 3점 경로 등).

## 6. 바뀐 파일 (12-18 ~ 19, 모두 옵션·기본값은 예전과 같음)
- `il_policy_node.py`: 3번 칸 공구별 모델(`--slot3-<공구>`), p4 없으면 알기 쉬운 오류
- `mobile_robot_arm/scripts/il_record_ros.py` · `il_run_ros.py`(+ `--hold-high`) · `mobile_robot_arm/il_core.py`: 3점 경로(p4 없음), 이동 속도(넓은 곳 0.95 rad/s), 리더 맞추기 한 줄 표시, `--leader-wrist`
- `il_cam.py` · `il_common.py`: 카메라를 번호로 엶 (경로 이름으로는 OpenCV 판에 따라 검은 화면)
- `tray_teach.py` · `grip_teleop.py`(새): 리더 따라가기 때 손목 회전만 속도 상한 해제, 쥐면 꽉 쥐기 조종 `arm_grip`
- `scripts/arm_aliases.sh`(새): `arm_*` 명령 모음
- `mobile_robot_navigation`: door 좌표 최적화, openarm_pre amcl 맞춤, 이미 도착이면 안 움직임 / `mobile_robot_docking`: `dock_teach min_mid`
