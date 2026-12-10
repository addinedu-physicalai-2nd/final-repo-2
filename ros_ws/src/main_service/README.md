# main_service — 메인 서버 (5090, ROS_DOMAIN_ID 50)

음성 의도(VoiceIntent)를 받아 모듈 작업 순서를 정해 시키고, 결과·상태를 모은다. C++ (rclcpp + cpp-httplib).

```
ai_service ──HTTP POST :8090/voice_intent──▶ main_node ──▶ JobManager (작업 큐, 한 번에 하나: 모바일이 한 대)
                                                 │  TaskCommand ▶ /<module>/task/command
                                                 │  TaskEvent · ModuleState ◀ /<module>/task/event · /<module>/state
                                                 │  MobileSlotState ◀ /mobile/slots   AssemblyTrayState ◀ /assembly/tray
                                                 └─ GET :8090/api/state (작업·모듈 상태 JSON, 관제 UI 가 붙을 자리)
```
모듈 PC(51 오픈암 · 52 조립 · 53 모바일)와는 domain_bridge 로 `factory_interfaces` 토픽만 오간다 (브리지 설정은 아직 없음).

## 작업 흐름 (VoiceIntent action → 작업)
| 말 (호출어 `핑키야`) | action | main_service 가 시키는 순서 |
|---|---|---|
| 부품 두 개 가져와 | `fetch_product` (count) | mobile `go_area(area=assembly)` → assembly `deliver(count)` → mobile `come_to_person` |
| 드라이버 가져와 | `fetch` (tool) | 모바일 칸에 실려 있으면 mobile `fetch_tool(tool, slot)` |
| | | 없으면 mobile `go_area(area=openarm)` → openarm `load_tool(tool, 빈 칸)` → mobile `fetch_tool(tool, slot)` |
| 1번 칸에 넣어줘 · 받쳐줘 · 제자리로 · 이리 와 · A구역으로 가 | `store` `support` `home` `come` `go` | mobile `store_tool` `support_tray` `arm_home` `come_to_person` `go_area` 한 단계 |
| 됐어 | `done` | mobile `confirm` **바로** (큐 안 거침: 받쳐 주기 같은 하던 일을 끝내는 말) |
| 멈춰 | `stop` | 지금 단계 모듈에 `cancel(target_task_id)` + 기다리는 작업 모두 취소 |
| (모르는 말) | `unknown` | 무시 (로그만) |

- 단계 하나 = TaskCommand 하나. 그 단계의 `SUCCEEDED` 가 오면 다음 단계 (`go_area` SUCCEEDED = 도킹 완료, `deliver`·`load_tool` SUCCEEDED = 적재 완료)
- `FAILED`·`REJECTED`·`CANCELED` 가 오면 그 작업은 끝 (실패/취소), 다음 작업 시작
- `ACCEPTED` 가 `resend_s` 안에 안 오면 **같은 task_id** 로 다시 보냄 (모듈은 중복 무시), `resend_max` 번 넘으면 실패 "응답 없음"
- 공구가 실려 있나: `/mobile/slots` (MobileSlotState, 모바일 위 카메라 확인). 받기 전에는 빈 칸으로 봄 → 오픈암을 거침
- 오픈암 적재 뒤: `slot_confirm_timeout_s` > 0 이면 `/mobile/slots` 에 그 공구가 보일 때까지 기다림, 0(기본)이면 실었다고 보고 바로 다음
- task_id: `m<월일-시분초>-<번호>-<단계>` (켤 때 시각을 넣어 다시 켜도 안 겹침)
- 이름(`deliver`, `load_tool`, `go_area` 의 area 값)은 main_service 쪽 제안. 모듈 담당이 바꾸면 `config/main_service.yaml` 과 `factory_interfaces/README.md` 를 같이 바꿈

## 파일
| 파일 | 하는 일 |
|---|---|
| `src/main_node.cpp` | ROS 연결 (모듈별 pub/sub), HTTP (`/voice_intent`, `/api/state`) |
| `include/main_service/job_manager.hpp`, `src/job_manager.cpp` | 작업 큐·단계 진행 (ROS 없음 → gtest) |
| `include/main_service/json.hpp` | VoiceIntent JSON 읽기 |
| `test/test_job_manager.cpp` | 흐름·실패·다시 보내기·멈춰 시험 |
| `tools/fake_modules.py` | 가짜 mobile·assembly·openarm (로봇 없이 시험) |
| `config/main_service.yaml` | 포트, 도킹 장소 이름, 다시 보내기, 칸 확인 기다림 |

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
ros2 launch main_service main_service.launch.py              # 실제 모듈 (domain_bridge 필요)
ros2 launch main_service main_service.launch.py fake:=true   # 가짜 모듈로 흐름 시험

# 다른 터미널: 음성 대신 글로
cd ~/projects/final-repo-2/ai_service && source ~/venvs/ai_service/bin/activate
python -m ai_service --text "핑키야 부품 두 개 가져와"
curl -s localhost:8090/api/state | python3 -m json.tool          # 다른 PC: http://<5090 IP>:8090/api/state
```
가짜 모듈 옵션: `ros2 run main_service fake_modules.py --ros-args -p delay:=0.5 -p fail:=deliver -p silent:=openarm -p "loaded:=['', 'hammer']"`

## 아직 없는 것
- domain_bridge 설정 (50 ↔ 51/52/53, `factory_interfaces` 토픽)
- DB 기록 (5090 로컬 MySQL), 관제 UI (지금은 `/api/state` JSON 만)
- 모듈 쪽: 조립 `deliver`, 오픈암 `load_tool`, 모바일 `go_area(assembly|openarm)`·`/mobile/slots`
