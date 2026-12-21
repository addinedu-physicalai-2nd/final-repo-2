# main_service — 메인 서버 (5090, ROS_DOMAIN_ID 50)

음성 의도(VoiceIntent)를 받아 모듈 작업 순서를 정해 시키고, 결과·상태를 모은다. C++ (rclcpp + cpp-httplib).

```
ai_service ──HTTP POST :8090/voice_intent──▶ main_node ──▶ JobManager (작업 큐, 한 번에 하나: 모바일이 한 대)
                                                 │  TaskCommand ▶ /<module>/task/command
                                                 │  TaskEvent · ModuleState ◀ /<module>/task/event · /<module>/state
                                                 │  MobileSlotState ◀ /mobile/slots   AssemblyTrayState ◀ /assembly/tray
                                                 ├─ GET :8090/  관제 UI (web/index.html)   GET :8090/api/state
                                                 └─ DBManager ──▶ MySQL (5090 로컬, db/schema.sql)   GET·POST :8090/api/db/*
```
모듈 PC(51 오픈암 · 52 조립 · 53 모바일)와는 domain_bridge 로 `factory_interfaces` 토픽만 오간다 (`config/domain_bridge.yaml`, main 런치가 같이 켬).

## 모바일 칸 (12-17 바뀜)
- **1 = 주슬롯** (핑키 가운데): OMX 가 집어 두고 꺼내는 칸. 공구는 한 번에 하나만 실어 나름
- **2 = 보조슬롯** (바깥): 오픈암 오른팔이 닿는 칸. 반납할 공구는 여기서 오른팔이 직접 집어 감
- 모바일 홈 = 오픈암 앞 도킹 (`go_area(openarm)`). 반납이 끝나면 거기서 기다림

## 작업 흐름 (VoiceIntent action → 계획)
작업을 받으면 **계획(plan)** 을 세운다. 계획 한 줄 = 모듈 명령 1~2개를 **같이** 보내고, 다 SUCCEEDED 가 와야 다음 줄 (`∥` = 동시).
관제 UI 가 이 계획을 그대로 상자로 그린다.

| 말 (호출어 `핑키야`) | action | 계획 |
|---|---|---|
| 부품 두 개 가져와 | `fetch_product` (count) | mobile `go_area(assembly)` → assembly `deliver(count)` → mobile `come_to_person` |
| 부품 세 개 작업장으로 갖다줘 | `fetch_product` (count, area=workspace) | … → mobile `go_area(workspace)` |
| 망치 가져와 | `fetch` (tool) | ① 다른 공구가 실려 있으면 먼저 **반납** (아래) |
| | | ② openarm `pick_tool(tool)` ∥ mobile `go_area(openarm)` (이미 도킹돼 있으면 pick 만). 집기는 트레이 든 채 `right_receive` 까지 |
| | | ②' 둘 다 끝나면 (= 도킹 완료) openarm `tray_out` — 트레이를 모바일 쪽(`right_cart_omx`)으로 (12-21, `tray_out: true`) |
| | | ③ mobile `take_from_tray(tool, slot=1)` — 트레이에서 집어 들고 기다림 → (WAIT_CLEAR) openarm `tray_home` → 끝나면 mobile `confirm` → 주슬롯에 넣음 |
| | | ④ mobile `come_to_person` → ⑤ mobile `fetch_tool(tool, 1)` (사람 앞에서 주슬롯 공구를 들어 줌, 끝나면 칸 비움) |
| 망치 작업장으로 가져와 | `fetch` (tool, area=workspace) | ①~③ 같음 → ④ mobile `go_area(workspace)` 로 끝 (그다음 "이리 와" = 사람에게 오기만) |
| 부품 두 개랑 망치 가져와 | `fetch_product` (count, **tool**) | 한 작업 `DT`: ① mobile `go_area(assembly)` → ② assembly `deliver(count)` → ③ openarm `pick_tool(tool)` ∥ mobile `go_area(openarm)` (모바일이 오픈암으로 출발할 때 집기 시작) → ④ `take_from_tray` (위 ③과 같음) → ⑤ 사람에게 + `fetch_tool` (작업장을 말하면 `go_area(workspace)` 로 끝). 단, 모바일이 오픈암 칸에 주차돼 있고 공구가 안 실려 있으면 **오픈암 먼저**: `pick_tool` → `take_from_tray` → `go_area(assembly)` → `deliver` → ⑤ (나가는 길이 조립 셀을 지나서 약 2.7 m 짧고 도킹 한 번 줄어) |
| | | 다른 공구 반납이 필요하면 ② 뒤에 도킹 → 반납 → pick 순서 (공구만일 때와 같음). 공구가 이미 실려 있으면 오픈암을 거치지 않음 |
| | | 이미 그 공구가 실려 있으면 오픈암 안 거침: `come_to_person`(이미 사람 앞이면 생략) → `fetch_tool`, 구역을 말했으면 `go_area` 만 |
| 도끼 반납해 | `return` (tool, 없으면 실린 것) | mobile `go_area(openarm)` (이미 거기면 생략) → 주슬롯이면 mobile `move_to_aux(tool, slot=2)` → openarm `hang_tool(tool, slot=2)` |
| 지금 모바일에 뭐 실려 있어 | `ask_load` | **바로** 장부로 대답 → `/robot/say` (브리지 50→53) → 모바일 `tts_node` 스피커 ("가운데 칸에 도끼가 실려 있어요") |
| 이리 와 | `come` | mobile `come_to_person` (작업장에서 "이리 와" = 사람에게) |
| 1번 칸에 넣어줘 · 받쳐줘 · 제자리로 · 작업장으로 와 | `store` `support` `home` `go` | mobile 한 단계 (`store_tool` 은 빈 칸 중 주슬롯 먼저) |
| 됐어 | `done` | mobile `confirm` **바로** (큐 안 거침) |
| 멈춰 | `stop` | 지금 줄의 안 끝난 명령마다 `cancel` + 기다리는 작업 모두 취소 |

- 트레이 받기 (③): 모바일이 RUNNING(message `WAIT_CLEAR`) 이나 ModuleState WAITING(그 task_id) 을 알리면 같은 줄에 openarm `tray_home` 을 더함.
  `tray_home` SUCCEEDED (또는 `take_confirm_stage` 로 정한 stage, 예 `placing`) 에 mobile `confirm` 한 번. 모바일이 넣고 SUCCEEDED 해야 다음 줄.
  모바일이 기다림 없이 끝나면 `tray_home` 만 보내고 confirm 은 안 보냄. `tray_home` 이 실패하면 모바일 받기에 cancel (공구 든 채 멈춤 → 사람이 정리)
- 실패: 한 줄 안에서 하나라도 `FAILED`·`REJECTED`·`CANCELED` 면 같은 줄의 나머지에 `cancel` → 작업 실패 → 다음 작업
- `ACCEPTED` 가 `resend_s` 안에 안 오면 그 명령만 **같은 task_id** 로 다시 보냄, `resend_max` 넘으면 "응답 없음" 실패 (응답 없는 모듈에는 cancel 안 보냄)
- ACCEPTED 뒤 시간 제한 `step_timeout` (type 별 초, 0 = 없음) · 모듈 침묵 `module_silence_s` · ERROR 바로 실패 · PAUSED 동안은 시간 안 셈
- **장부**: 시작값 `mobile_slots_init` → `/mobile/slots` 가 오면 그 값. 그 전에는 성공한 명령으로 맞춤:
  `take_from_tray` 1=공구 · `move_to_aux` 1=빈칸 2=공구 · `hang_tool` 2=빈칸 · `fetch_tool` 그 칸=빈칸 · `store_tool` 그 칸=공구. 모바일 위치(`mobile_at`)는 `go_area` 성공 때 그 구역, `come_to_person` 뒤 `person`
- 실린 공구를 모르면(`"?"`) 반납할 수 없어 공구 작업은 실패
- job_id: `D` 부품 · `TB` 공구 가져오기 · `TR` 반납 · `TS` 넣기 · `A` 조립 · `H` 받쳐 주기 · `C` 이리 와 · `R` 복귀 · `G` 장소 이동. **DB 가 켜져 있으면 마지막 번호에서 이어감**
- task_id: 명령마다 `c<켠 시각>-<번호>`. 예: "망치 가져와"(도끼 실림) = TB1 → go_area · move_to_aux · hang_tool · pick_tool∥(생략) · take_from_tray(+tray_home·confirm) · go_area
- 명령 이름(`pick_tool` `tray_home` `hang_tool` `move_to_aux`)은 main 쪽 제안 (12-17), 모바일 받기는 `take_from_tray` (12-19 모바일 담당 이름). 모듈 담당이 바꾸면 `config/main_service.yaml` 과 `factory_interfaces/README.md` 를 같이 바꿈

## 구조 (클래스)
```
main_node (MainNode: 네 객체를 만들고 콜백으로 잇기만 함, 50 ms 타이머)
 ├─ ClientLinkManager  HTTP (사람·AI 쪽): POST /voice_intent, GET /api/state, /api/db/*, 관제 UI 정적 파일
 ├─ FleetLinkManager   ROS (로봇 쪽): 모듈별 TaskCommand 송신, TaskEvent·ModuleState·/mobile/slots·/assembly/tray 수신
 ├─ JobManager         작업 큐·계획·진행 (ROS·HTTP 모름 → gtest)
 └─ DBManager          MySQL 기록 (큐 + 쓰기 스레드, 끊기면 다시 연결) · DB 관리 API (조회·삭제·정리·초기화)
```
ROS 를 아는 건 FleetLinkManager 와 MainNode(파라미터·타이머·로그)뿐이고, 판단(JobManager)·기록(DBManager)·HTTP(ClientLinkManager)는 ROS 를 모른다.

## 파일
| 파일 | 하는 일 |
|---|---|
| `src/main_node.cpp` | MainNode: 파라미터, 객체 연결, 타이머(의도 꺼내기 → submit, tick, 상태 JSON) |
| `client_link_manager.hpp/.cpp` | HTTP 서버 (자기 스레드, 받은 의도는 줄에만 넣음), VoiceIntent JSON 읽기 |
| `fleet_link_manager.hpp/.cpp` | 모듈별 pub/sub, 모듈 상태·조립 트레이 보관 |
| `job_manager.hpp/.cpp` | 작업 큐·계획(PlanStep)·동시 명령 진행, 다시 보내기, 멈춰, 칸 장부 |
| `db_manager.hpp/.cpp` | MySQL 기록·관리 API (`db_enabled`, 비밀번호는 환경변수 `MAIN_DB_PASSWORD`) |
| `db/schema.sql` · `db/setup_mysql.sh` | 표·뷰 정의 (여러 번 실행해도 됨) · DB·계정 만들기 |
| `web/index.html` | 관제 UI (관제 탭 + DB 관리 탭, 파일 하나) |
| `include/main_service/json.hpp` | 작은 JSON 도우미 |
| `test/test_job_manager.cpp` | 흐름·실패·다시 보내기·멈춰 시험 |
| `tools/fake_modules.py` | 가짜 mobile·assembly·openarm (로봇 없이 시험) |
| `config/main_service.yaml` | 포트, 도킹 장소 이름, 공구 목적지, 다시 보내기, 시간 제한, DB |

## 빌드·시험
```bash
source /opt/ros/jazzy/setup.bash
cd ~/projects/final-repo-2/ros_ws
colcon build --packages-up-to main_service
colcon test --packages-select main_service && colcon test-result --verbose
```

## DB (5090 로컬 MySQL, 처음 한 번)
```bash
sudo apt install mysql-server libmysqlclient-dev      # libmysqlclient-dev 가 없으면 DB 없이 빌드됨 (경고만)
cd ~/projects/final-repo-2/ros_ws/src/main_service/db && ./setup_mysql.sh   # factory DB·계정 + 표 (비밀번호 입력)
echo 'export MAIN_DB_PASSWORD=<그 비밀번호>' >> ~/.bashrc                    # 레포에는 안 넣음
```
- 표: `voice_intents`(들은 말) · `jobs`(작업, 계획 문자열·걸린 시간) · `task_commands`(모듈 명령, 보냄·수락·끝 시각, 다시 보낸 수) · `task_events` · `module_states`(바뀔 때만) · `mobile_slots`(바뀔 때만)
- 뷰: `v_daily_jobs`(날짜·종류별 성공/실패/평균) · `v_step_stats`(명령 type 별 성공률·평균 시간)
- 기본으로 켜짐 (`db_enabled: true`, `db_user: factory`). MySQL 이 없거나 비밀번호가 없으면 로그 한 줄 남기고 기록 없이 돈다. 끄려면 `-p db_enabled:=false`

## 관제 UI
브라우저로 `http://<5090 IP>:8090/`
- **관제 탭**: 왼쪽 = 조립+모바일(부품), 오른쪽 = 오픈암+모바일(공구). 작업이 돌면 그 구역에 테두리, 계획 상자가 대기 → 진행(테두리 깜빡) → 끝/실패로 바뀜. 아래에 모듈 상태·모바일 위치·주/보조 슬롯·작업 목록·로그. 위 버튼으로 음성 없이 명령 (`/voice_intent`, source `ui`)
- **DB 관리 탭**: 작업 조회(상태·종류·기간·검색, 누르면 명령 시간표), 들은 말·이벤트·상태 변화·칸 기록·통계, 선택 삭제 · 날짜 이전 정리 · N일만 남기기 · 전체 초기화(“초기화” 입력)

## 실행 (5090)
```bash
export ROS_DOMAIN_ID=50
source ~/projects/final-repo-2/ros_ws/install/setup.bash
ros2 launch main_service main_service.launch.py              # 실제 모듈 (main + domain_bridge)
ros2 launch main_service main_service.launch.py fake:=true   # 가짜 모듈로 흐름 시험 (브리지 안 켬)
ros2 launch main_service main_service.launch.py fake_only:=mobile   # 모바일만 가짜, 조립 셀은 진짜 (브리지에서 모바일 토픽은 뺌)

# 다른 터미널: 음성 대신 글로
cd ~/projects/final-repo-2/ai_service && source ~/venvs/ai_service/bin/activate
python -m ai_service --text "핑키야 부품 두 개 가져와"
python -m ai_service --mic        # 5090 에 꽂은 무선 마이크로 ("핑키야, 부품 세 개 작업장으로 갖다줘")
curl -s localhost:8090/api/state | python3 -m json.tool          # 다른 PC: http://<5090 IP>:8090/api/state
```
가짜 모듈 옵션: `ros2 run main_service fake_modules.py --ros-args -p delay:=0.5 -p fail:=hang_tool -p silent:=openarm -p "loaded:=['axe', '']"` (loaded = [주슬롯, 보조슬롯])

## domain_bridge (50 ↔ 51·52·53)
`config/domain_bridge.yaml`: 명령(`/<module>/task/command`)은 50 → 모듈, 보고(`task/event`·`state`)와 `/mobile/slots`·`/assembly/tray` 는 모듈 → 50.
QoS 는 보내는 쪽에 자동으로 맞춤. 처음 한 번 설치: `sudo apt install ros-jazzy-domain-bridge`
- 5090 과 모듈 노트북이 같은 네트워크(서브넷)에 있어야 함 (DDS 가 서로 찾음)
- 확인 (5090): `ROS_DOMAIN_ID=50 ros2 topic echo /assembly/state` 에 조립 셀 상태가 1초마다 오면 연결됨
- 모듈 쪽은 자기 도메인(52·53)에서 그대로 켜면 됨. 브리지는 5090 에서만 돈다

## 아직 없는 것
- 모듈 쪽 새 명령은 12-19 에 구현됨 (오픈암 `pick_tool` · `tray_home` · `hang_tool` = task_runner, 모바일 `take_from_tray` · `move_to_aux`). main 과 함께 실기 시험은 아직
