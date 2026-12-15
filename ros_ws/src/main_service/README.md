# main_service — 메인 서버 (5090, ROS_DOMAIN_ID 50)

음성 의도(VoiceIntent)를 받아 모듈 작업 순서를 정해 시키고, 결과·상태를 모은다. C++ (rclcpp + cpp-httplib).

```
ai_service ──HTTP POST :8090/voice_intent──▶ main_node ──▶ JobManager (작업 큐, 한 번에 하나: 모바일이 한 대)
                                                 │  TaskCommand ▶ /<module>/task/command
                                                 │  TaskEvent · ModuleState ◀ /<module>/task/event · /<module>/state
                                                 │  MobileSlotState ◀ /mobile/slots   AssemblyTrayState ◀ /assembly/tray
                                                 └─ GET :8090/api/state (작업·모듈 상태 JSON, 관제 UI 가 붙을 자리)
```
모듈 PC(51 오픈암 · 52 조립 · 53 모바일)와는 domain_bridge 로 `factory_interfaces` 토픽만 오간다 (`config/domain_bridge.yaml`, main 런치가 같이 켬).

## 작업 흐름 (VoiceIntent action → 작업)
| 말 (호출어 `핑키야`) | action | main_service 가 시키는 순서 |
|---|---|---|
| 부품 두 개 가져와 | `fetch_product` (count) | mobile `go_area(area=assembly)` → assembly `deliver(count)` → mobile `come_to_person` |
| 부품 세 개 작업장으로 갖다줘 | `fetch_product` (count, area=workspace) | mobile `go_area(area=assembly)` → assembly `deliver(count)` → mobile `go_area(area=workspace)` |
| 드라이버 가져와 | `fetch` (tool) | 모바일 칸에 실려 있으면 mobile `fetch_tool(tool, slot)` |
| | | 없으면 mobile `go_area(area=openarm)` → openarm `load_tool(tool, 빈 칸)` → mobile `fetch_tool(tool, slot)` |
| 1번 칸에 넣어줘 · 드라이버 받아줘 · 받쳐줘 · 제자리로 · 이리 와 · 작업장으로 와 | `store` `support` `home` `come` `go` | mobile `store_tool` `support_tray` `arm_home` `come_to_person` `go_area(workspace)` 한 단계 (말로 가는 구역은 작업장뿐) |
| 됐어 | `done` | mobile `confirm` **바로** (큐 안 거침: 받쳐 주기 같은 하던 일을 끝내는 말) |
| 멈춰 | `stop` | 지금 단계 모듈에 `cancel(target_task_id)` + 기다리는 작업 모두 취소 |
| (모르는 말) | `unknown` | 무시 (로그만) |

- 단계 하나 = TaskCommand 하나. 그 단계의 `SUCCEEDED` 가 오면 다음 단계 (`go_area` SUCCEEDED = 도킹 완료, `deliver`·`load_tool` SUCCEEDED = 적재 완료)
- `FAILED`·`REJECTED`·`CANCELED` 가 오면 그 작업은 끝 (실패/취소), 다음 작업 시작
- `ACCEPTED` 가 `resend_s` 안에 안 오면 **같은 task_id** 로 다시 보냄 (모듈은 중복 무시), `resend_max` 번 넘으면 실패 "응답 없음"
- **ACCEPTED 뒤 시간 제한** (`step_timeout`, type 별 초): 넘기면 그 모듈에 `cancel(target_task_id)` 를 보내고 작업 실패 → 다음 작업. `support_tray`·`assemble` 처럼 사람이 끝내는 일은 0(제한 없음)
- **모듈 상태 감시** (ModuleState, 모듈은 1 s 주기로 보냄): 지금 단계 모듈이
  - `module_silence_s`(5 s) 넘게 상태를 안 보내면 실패 (꺼짐·끊김). 상태를 한 번도 안 보낸 모듈은 시간 제한만 적용
  - 단계를 보낸 뒤 ERROR 를 보내면 바로 실패
  - PAUSED (사람 확인·정지) 인 동안은 시간 제한을 세지 않음
- **모바일 칸 장부** (공구가 실려 있나): 시작값 `mobile_slots_init` → `/mobile/slots`(모바일 위 카메라 확인)가 오면 그 값으로 바뀜.
  모바일이 보내기 전까지는 main 이 직접 맞춤: `store_tool` 성공 → 그 칸 = 공구 (공구 모르면 `"?"` = 차 있음), `load_tool` 성공 → 그 칸 = 공구, `fetch_tool` 성공 → 빈 칸
- 칸이 다 차 있으면 공구 작업은 오픈암으로 가지 않고 바로 실패 (실을 자리 없음)
- 오픈암 적재 뒤: `slot_confirm_timeout_s` > 0 이면 `/mobile/slots` 에 그 공구가 보일 때까지 기다림, 0(기본)이면 실었다고 보고 바로 다음
- job_id (작업 번호): 사람 명령 하나에 하나, `<종류><번호>` 켤 때 1부터 (나중에 DB 에서 이어받기: `JobManager::set_job_seq`)
  `D` 부품 가져오기(배달) · `A` 조립 · `TB` 공구 가져오기 · `TS` 공구 넣기 · `H` 받쳐 주기 · `C` 이리 와 · `R` 복귀 · `G` 장소 이동
- task_id: 모듈로 가는 명령마다 하나 `c<켠 시각>-<번호>` (다시 켜도 안 겹침). 됐어·취소도 새 번호, job_id 는 딸린 작업 것
- 예: "부품 3개 가져와" = D1 → go_area `c1214152500-1` · deliver `c1214152500-2` · come_to_person `c1214152500-3` (job_id 다 D1)
- 이름(`deliver`, `load_tool`, `go_area` 의 area 값)은 main_service 쪽 제안. 모듈 담당이 바꾸면 `config/main_service.yaml` 과 `factory_interfaces/README.md` 를 같이 바꿈

## 구조 (클래스)
```
main_node (MainNode: 네 객체를 만들고 콜백으로 잇기만 함, 50 ms 타이머)
 ├─ ClientLinkManager  HTTP (사람·AI 쪽): POST /voice_intent 받기, GET /api/state 내보내기 (관제 UI 자리)
 ├─ FleetLinkManager   ROS (로봇 쪽): 모듈별 TaskCommand 송신, TaskEvent·ModuleState·/mobile/slots·/assembly/tray 수신
 ├─ JobManager         작업 큐·단계 진행 (ROS·HTTP 모름 → gtest)
 └─ DBManager          기록 자리 (record_intent/command/event/job/slots). 지금은 꺼짐, MySQL 붙일 곳
```
ROS 를 아는 건 FleetLinkManager 와 MainNode(파라미터·타이머·로그)뿐이고, 판단(JobManager)·기록(DBManager)·HTTP(ClientLinkManager)는 ROS 를 모른다.

## 파일
| 파일 | 하는 일 |
|---|---|
| `src/main_node.cpp` | MainNode: 파라미터, 객체 연결, 타이머(의도 꺼내기 → submit, tick, 상태 JSON) |
| `client_link_manager.hpp/.cpp` | HTTP 서버 (자기 스레드, 받은 의도는 줄에만 넣음), VoiceIntent JSON 읽기 |
| `fleet_link_manager.hpp/.cpp` | 모듈별 pub/sub, 모듈 상태·조립 트레이 보관 |
| `job_manager.hpp/.cpp` | 작업 큐·단계 진행, 다시 보내기, 멈춰 |
| `db_manager.hpp/.cpp` | 기록 자리 (`db_enabled`, 비밀번호는 환경변수 `MAIN_DB_PASSWORD`) |
| `include/main_service/json.hpp` | 작은 JSON 도우미 |
| `test/test_job_manager.cpp` | 흐름·실패·다시 보내기·멈춰 시험 |
| `tools/fake_modules.py` | 가짜 mobile·assembly·openarm (로봇 없이 시험) |
| `config/main_service.yaml` | 포트, 도킹 장소 이름, 다시 보내기, 칸 확인 기다림, DB |

## 빌드·시험
```bash
source /opt/ros/jazzy/setup.bash
cd ~/projects/final-repo-2/ros_ws
colcon build --packages-up-to main_service
colcon test --packages-select main_service && colcon test-result --verbose
```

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
가짜 모듈 옵션: `ros2 run main_service fake_modules.py --ros-args -p delay:=0.5 -p fail:=deliver -p silent:=openarm -p "loaded:=['', 'hammer']"`

## domain_bridge (50 ↔ 51·52·53)
`config/domain_bridge.yaml`: 명령(`/<module>/task/command`)은 50 → 모듈, 보고(`task/event`·`state`)와 `/mobile/slots`·`/assembly/tray` 는 모듈 → 50.
QoS 는 보내는 쪽에 자동으로 맞춤. 처음 한 번 설치: `sudo apt install ros-jazzy-domain-bridge`
- 5090 과 모듈 노트북이 같은 네트워크(서브넷)에 있어야 함 (DDS 가 서로 찾음)
- 확인 (5090): `ROS_DOMAIN_ID=50 ros2 topic echo /assembly/state` 에 조립 셀 상태가 1초마다 오면 연결됨
- 모듈 쪽은 자기 도메인(52·53)에서 그대로 켜면 됨. 브리지는 5090 에서만 돈다

## 아직 없는 것
- DB 기록 (5090 로컬 MySQL), 관제 UI (지금은 `/api/state` JSON 만)
- 모듈 쪽: 조립 `deliver`, 오픈암 `load_tool`, 모바일 `go_area(assembly|openarm)`·`/mobile/slots`
