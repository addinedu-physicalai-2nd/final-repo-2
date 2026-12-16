# 인터페이스 명세: 이동 로봇 모듈과 주고받는 것

> 팀원·메인 시스템용. **이 문서에 있는 이름으로만** 우리 모듈과 연결하면 됩니다.
> 코드와 어긋나지 않게 `tests/test_interfaces_doc.py` 가 코드의 토픽·서비스가 여기 다 있는지 검사합니다.

## 0. 안정 등급 (앞으로 바뀌나?)

| 표시 | 뜻 | 팀원이 할 일 |
|---|---|---|
| 🟢 **유지** | 바깥 약속. 구조를 바꿔도 이름·뜻 유지 | 마음 놓고 써도 됨 |
| 🟡 **형식 변경 예정** | 이름·뜻은 유지, **JSON 글자 → 타입 메시지/Action** 으로 바뀜 (다음 순서 4번) | 써도 되지만 JSON 파싱은 한 곳에 모아 두기 |
| 🔴 **안쪽** | 우리 모듈 내부 연결. 팔을 ros2_control 로 바꾸면(다음 순서 2번) 바뀌거나 없어짐 | 기대지 말 것 |

> 팀 전체 네임스페이스(예: `/mobile_robot/...`)를 정하면 **모든 이름 앞에 붙는 것만** 바뀝니다 → `TEAM_GUIDE.md` 3장 (팀 합의 필요).

---

## 1. 메인 시스템이 쓰는 입구 (가장 중요)

```mermaid
flowchart LR
    MAIN["메인 시스템<br/>(팀)"]
    CMD["command_node<br/>(말과 같은 입구)"]
    MIS["mission_node<br/>(가져와줘)"]
    GUARD["wheel_guard<br/>(바퀴 잠금)"]
    APP["approach_node<br/>(이리 와)"]
    MAIN -->|"/voice/command"| CMD
    MAIN -->|"/mission/request"| MIS
    MAIN -->|"/robot/stop_lock"| GUARD
    CMD --> MIS
    CMD --> APP
    MIS -.->|"/mission/state"| MAIN
    APP -.->|"/follow/state"| MAIN
    CMD -.->|"/robot/event (모든 노드)"| MAIN
```

| 하고 싶은 것 | 방법 | 등급 |
|---|---|---|
| **말로 하는 것과 똑같이 시키기** | `/voice/command` (String) 에 문장. 예: `"드라이버 가져와줘"`, `"이리 와"`, `"멈춰"`, `"받쳐줘"`, `"됐어"` | 🟢 |
| 공구 가져오게 하기 | `/mission/request` (String, JSON) `{"cmd":"fetch","tool":"driver"}` | 🟡 → Action `Fetch` |
| 공구를 칸에 넣게 하기 (사람 → 칸) | `/mission/request` (String, JSON) `{"cmd":"store","slot":1,"tool":""}` (slot 이나 tool 하나는 있어야 함) | 🔴 시험 중 (D55) |
| 임무 멈춤 / "됐어" / 제자리로 | `/mission/request` `{"cmd":"cancel"}` / `{"cmd":"confirm"}` / `{"cmd":"home"}` (멈춘 뒤 정리는 confirm) | 🟡 |
| 바퀴 멈춤 잠금 | `/robot/stop_lock` (Bool, **TRANSIENT_LOCAL**) true = 잠금, false = 풀기 | 🟢 |
| 손 든 사람에게 오게 하기 | 서비스 `/person/select` (Trigger) → `/follow/enable` (SetBool, true) | 🟢 |
| 임무 상태 보기 | `/mission/state` (String, TRANSIENT_LOCAL) → 4장 값 목록 | 🟢 (값 이름 유지) |
| 서버 명령의 결과 (12-14) | 요청에 `"task_id"` 를 넣으면 `/mission/event` (String, JSON) `{"task":"t-1","event":"started\|done\|failed\|stopped","message":"…"}`. 팀 통역 노드(`mobile_robot_link`)가 TaskEvent 로 바꿈. 조립 셀 `/mission/event` 와 같은 모양 | 🟡 |
| 이리 와 상태 보기 | `/follow/state` (String) → 4장 | 🟢 |
| 무슨 일이 있었나 | `/robot/event` (String, JSON) → 3장 | 🟡 → `RobotEvent` |
| 로봇에게 말시키기 | `/robot/say` (String, 그냥 문장) | 🟢 |

> 가장 쉬운 연결은 `/voice/command` 입니다. 음성 인식이 보내는 것과 **같은 토픽**이라, 메인 시스템이 글자로 보내면 사람이 말한 것과 똑같이 동작합니다 (호출어 "핑키야"는 빼고).

---

## 2. 전체 토픽·서비스

### 2-1. 음성 (`mobile_robot_voice`)
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/voice/text` | String | stt_node → | 들린 문장 전부 (확인용) | 🟢 |
| `/voice/command` | String | stt_node, **메인 시스템** → command_node (arm_bridge 선택) | 호출어 뒤 명령 문장 | 🟢 |
| `/command/intent` | String (JSON) | command_node → | 해석 결과 `{"action":"fetch","target":"driver",…}` (확인용) | 🟡 |
| `/robot/say` | String | 여러 노드 → tts_node | 읽어 줄 문장 | 🟢 |
| `/robot/stop_lock` | Bool (TRANSIENT_LOCAL) | command_node → wheel_guard | "멈춰" 바퀴 잠금 | 🟢 |

### 2-2. 인식 (`mobile_robot_perception`) — 카메라 두 대
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/person/target` | `mobile_robot_interfaces/PersonTarget` | front_camera_node → approach_node | 손 든 사람 방향(라디안, 왼쪽 +) | 🟢 |
| `/person/wrists` | String (JSON) | hand_camera_node → mission_node 등 | 손 카메라의 사람별 관절 (3장) | 🟡 → `HandFrame` |
| `/front/person/wrists` | String (JSON) | front_camera_node → mission_node | 앞 카메라의 사람별 관절 | 🟡 |
| `/person/debug_image/compressed`, `/front/person/debug_image/compressed` | CompressedImage | 인식 노드 → | 그림 그린 영상 (rqt 확인용) | 🟢 |
| `/camera/image/compressed`, `/front/camera/image/compressed` | CompressedImage | 인식 노드 → handover_recorder | 녹화용 영상 | 🟢 |
| `/camera/image_raw`, `/camera/image_raw/compressed`, `/camera/camera_info` | Image 등 | usb_cam → 인식 노드 | (예전 방식 `camera_source:=topic` 일 때만, `raised_hand.launch.xml`) | 🔴 |
| `/person/select` | 서비스 Trigger | → front_camera_node | 지금부터 8초 동안 손 든 사람 고르기 | 🟢 |
| `/person/reset` | 서비스 Trigger | → front_camera_node | 고른 사람 잊기 | 🟢 |
| `/hand_cam/person/target`, `/hand_cam/person/select`, `/hand_cam/person/reset` | (위와 같음) | hand_camera_node | 손 카메라 쪽은 안 씀 (이름만 피해 둠) | 🔴 |

### 2-3. 다가가기 (`mobile_robot_approach`)
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/follow/enable` | 서비스 SetBool | command_node, mission_node → approach_node | 이리 와 켜기/끄기 | 🟢 |
| `/follow/state` | String | approach_node → | 상태 (4장) | 🟢 |
| `/cmd_vel_follow` | Twist | approach_node → twist_mux | 바퀴 명령 (우선순위 50) | 🟢 |
| `/cmd_vel_dock` | Twist | docking_server·dock_assembly → twist_mux | 도킹 바퀴 명령 (우선순위 55, 팔 작업 잠금 60 에 막힘, 12-14) | 🟡 |
| `/dock/marker/ceiling` · `/dock/marker/table` | PoseStamped | track_marker (image_proc) → dock_assembly | 천장 id0 18 cm · 테이블 아래 id10 5 cm 자세 (카메라 hand_cam_optical_frame 기준) | 🟡 |
| `/detected_dock_pose` | PoseStamped | dock_assembly → docking_server | 지금 단계의 마커만 넘겨줌 (Nav2 SimpleNonChargingDock 입력) | 🟡 |
| `/dock_pose` | PoseStamped | docking_server → dock_assembly | 도킹 서버가 계산한 도킹 자리 — 우리 계산과 3 cm·3° 넘게 다르면 멈춤 | 🟡 |

### 2-4. 임무 (`mobile_robot_mission`)
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/mission/request` | String (JSON) | command_node, **메인 시스템** → mission_node | 임무 요청 (1장) | 🟡 → Action |
| `/mission/state` | String (TRANSIENT_LOCAL) | mission_node → | 임무 상태 (4장) | 🟢 |
| `/cmd_vel_mission` | Twist | mission_node → twist_mux | 바퀴 명령 (우선순위 80) | 🟢 |
| `/handover/record` | String | mission_node, calibration → handover_recorder | 녹화 `"start fetch-driver"` / `"stop"` | 🔴 |
| `/handover/debug` | String (JSON) | (지금 보내는 노드 없음) → handover_recorder | 예전 손 따라가기 값. 12-07 단순화 뒤 임무는 안 보냄, 녹화기는 받을 준비만 | 🔴 |

### 2-5. 바퀴 안전 (`mobile_robot_safety`) — 숫자는 `config/twist_mux.yaml`
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/cmd_vel_teleop` | Twist | 키보드 등 → twist_mux | 수동 조작 (우선순위 100) | 🟢 |
| `/cmd_vel_nav` | Twist | Nav2 → twist_mux | 지도 이동 (우선순위 10, Nav2 출력을 여기로) | 🟢 |
| `/cmd_vel_nav_raw` | Twist | Nav2 controller·behavior → velocity_smoother | Nav2 안쪽 (다듬기 전). 밖에서 쓰지 말 것 — 다듬은 출력은 `/cmd_vel` 또는 `/cmd_vel_nav` (navigation.launch `cmd_vel_out`, 12-16 D125) | 🟡 |
| `/cmd_vel_brake` | Twist | wheel_guard → twist_mux | 잠기는 순간 0 (255, **다른 노드 사용 금지**) | 🔴 |
| `/wheel_lock/stop`, `/wheel_lock/arm_moving`, `/wheel_lock/arm_busy` | Bool | wheel_guard → twist_mux | 잠금 (20Hz, 끊기면 잠긴 것으로) | 🔴 |
| `/cmd_vel_mux/active` | String | wheel_guard → mission_node | `"통과입력 막힌이유"` 예: `"mission arm_moving(follow)"` | 🟢 |
| `/cmd_vel` | Twist | **twist_mux 만** → 빅핑키 | 최종 바퀴 명령. **다른 노드는 직접 보내지 말 것** (잠금 우회) | 🟢 |

### 2-6. 팔 (`mobile_robot_arm`) — ros2_control 로 바꾸면 이 표가 바뀜
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/arm/state` | String | arm_bridge → 여러 노드 | 팔 상태 (4장) | 🟡 (값은 유지 목표) |
| `/arm/support`, `/arm/done`, `/arm/stop` | 서비스 Trigger | command_node → arm_bridge | 받쳐줘 / 됐어 / 멈춰 | 🟡 |
| 소켓 `127.0.0.1:5577` (JSON 한 줄) | TCP | mission_node·arm_bridge → arm_server | 경로 재생·상태·전류 | 🔴 **없어질 예정** |

ros2_control 전환 중 (`mobile_robot_arm_control`, D23~D25, `robot arm_backend:=ros2_control`). 팔 ros2_control 은 이름공간 `/omx` (빅핑키의 `/robot_description`·`/joint_states` 와 안 섞이게)
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/omx/joint_states` | sensor_msgs/JointState | joint_state_broadcaster → 누구나 | 팔 관절 rad (`joint1`=pan … `joint5`, `gripper_joint_1`). LeRobot ±100 = ±π | 🟢 (ROS 표준) |
| `/omx/arm_controller/follow_joint_trajectory`, `/omx/gripper_controller/follow_joint_trajectory` | 액션 FollowJointTrajectory | arm_node·arm_move → 컨트롤러 | 관절 경로 (팔 5개 / 그리퍼 따로) | 🟢 (ROS 표준) |
| `/omx/dynamic_joint_states` | control_msgs/DynamicJointState | joint_state_broadcaster → arm_node·mission_node | 모터별 값: `dxl11~13` Present Load, `dxl14~16` Present Current, `dxl16` Present Temperature (당김·온도) | 🟢 (ROS 표준) |
| `/omx/dynamixel_hardware_interface/dxl_state` | dynamixel_interfaces/DynamixelState | 드라이버 → arm_node | 모터별 힘 ON/OFF·오류 (원본은 힘 상태가 늘 false → 우리 패치로 실제 값) | 🟡 |
| `/arm/run` | 액션 mobile_robot_interfaces/ArmRun | mission_node → arm_node | 저장 경로·계산한 자세·그 자리 열기 (예전 소켓 'run'). 보정 도구도 씀(`arm_link`, `setup` = 보정 범위) | 🟡 |
| `/arm/home` | 서비스 Trigger | mission_node → arm_node | 찍어 둔 길로 home ("제자리로 가") | 🟡 |
| `/arm/lend` | 서비스 SetBool | il_policy_node → arm_node | 모방학습 정책이 팔을 빌림(true)·돌려줌(false). 빌린 동안 `/arm/state` = `moving_policy`, 다른 팔 명령은 거절 (D40) | 🔴 시험 중 |
| `/arm/lend_alive` | Bool | il_policy_node → arm_node | 빌린 동안 0.2초마다. 2초 끊기면 arm_node 가 거둠(stopped, 팔은 힘 유지) | 🔴 시험 중 |
| `/policy/run` | 액션 mobile_robot_interfaces/RunPolicy | mission_node → il_policy_node | 칸별 모델로 잡기(grasp)·내려놓기(place)·멈춘 뒤 정리(retreat), 넣어줘 받기(receive: 손목 카메라로 공구 기다림)·쥐었나 확인(check). 팀 factory_msgs/RunPolicy 제안 + tool·slot | 🔴 시험 중 |
| `/arm/policy_exec` | 액션 mobile_robot_interfaces/PolicyExec | il_policy_node(--executor cpp) → policy_executor(C++) | 잡기 따라가기를 C++ 에 맡김: 45 Hz(배속 곱)로 지금 동작을 따라가며 깊이·멂·시간·멈춰 검사, 쥠 고정. 결과 held/too_deep/too_far/timeout/slow/stopped (12-10, C++ 전환 ②) | 🔴 시험 중 |
| `/arm/policy_chunk` | mobile_robot_interfaces/ActionChunk | il_policy_node → policy_executor | 정책 스텝마다 지금 동작 + 앞으로 할 동작(stamp + i·dt). 파이썬이 늦어도 C++ 가 제때 이어 감, 1초 넘게 없으면 slow | 🔴 시험 중 |
| `/policy/camera_on` | Bool (TRANSIENT_LOCAL) | il_policy_node → hand_camera_node | true = 정책 노드가 위·손목 카메라를 씀 → 손 카메라는 장치를 놓음(USB 비움). 보내는 쪽이 없어지면 다시 엶 (D41) | 🔴 시험 중 |
| `/voice/busy` | Bool | stt_node → il_policy_node | 음성 인식이 받아 적는 동안 true (GPU 를 씀). 정책이 멈춘 원인 기록용 (12-09) | 🔴 시험 중 |
| `/omx/dynamixel_hardware_interface/set_dxl_torque` | 서비스 SetBool | arm_torque → 드라이버 | 힘 켜기/끄기. **끄기는 `arm_torque off` 로만 (home 에서만)** | 🟡 |
| `/dynamixel_hardware_interface/set_dxl_data`, `reboot_dxl` | 서비스 | — | 우리 패치에선 **거절** (힘이 빠짐) | 🔴 쓰지 말 것 |

### 2-7. 공용·기록
| 이름 | 타입 | 보냄 → 받음 | 뜻 | 등급 |
|---|---|---|---|---|
| `/robot/event` | String (JSON) | 거의 모든 노드 → event_console | 사건 한 줄 (3장) | 🟡 → `RobotEvent` |
| `/rosout` | rcl_interfaces/Log | ROS → event_console | 경고·오류를 콘솔에 | 🟢 |

### 2-8. 빅핑키가 주는 것 (우리가 받기만)
| 이름 | 타입 | 뜻 |
|---|---|---|
| `/odom` | nav_msgs/Odometry | 바퀴 주행 거리·회전 |
| `/scan_filtered` | sensor_msgs/LaserScan | 라이다 (빅핑키 필터 거친 것) |
| TF `odom → base_link → laser` | tf2 | 좌표계 (`PRINCIPLES.md` 6장) |

---

## 3. JSON 형식 (🟡 은 나중에 타입 메시지로)

**`/mission/request`**
```json
{"cmd": "fetch", "tool": "driver"}      // tool: driver | wrench (스패너 경로는 아직 미교시)
{"cmd": "cancel"}                        // 하던 임무를 그 자리에서 멈춤 (STOPPED, 팔 힘 유지)
{"cmd": "confirm"}                       // "됐어": 건네는 중이면 놓기, STOPPED 면 공구 정리
{"cmd": "home"}                          // 제자리로 (공구 들고 있으면 정리 후)
```

**`/robot/event`**
```json
{"icon": "🚗", "text": "도착 (1.04m)", "src": "approach_node"}
```

**`/person/wrists`**, **`/front/person/wrists`** (카메라 한 장마다)
```json
{"t": 1796181172.4, "w": 640, "h": 480,
 "people": [{"id": 3, "box": [x1, y1, x2, y2],
             "ls": [u, v, 신뢰도], "rs": [...], "le": [...], "re": [...],
             "lw": [...], "rw": [...], "lh": [...], "rh": [...]}]}
```
- 키: l/r = 사람 몸 기준 왼/오른, s 어깨, e 팔꿈치, w 손목, h 엉덩이. u, v = 화면 픽셀(v 는 아래로 커짐), 신뢰도 0~1 (0.5 미만은 믿지 말 것)

---

## 4. 상태 값 목록

| 토픽 | 값 |
|---|---|
| `/mission/state` | `IDLE` `CHECK` `PICK` `FIND_HAND` `FIT_DIST` `GIVE` `WAIT_TAKE` `RELEASE` `TURN_BACK` `PUT_BACK` `DONE` `FAILED` `STOPPED` (흐름 그림: `PRINCIPLES.md` 0-3) |
| `/follow/state` | `OFF` `NO_TARGET` `APPROACH …` `ARRIVED …` `BLOCKED …` `LOST` `TIMEOUT` `ARM_BUSY <팔 상태>` (뒤에 숫자가 붙을 수 있음: 첫 단어로 판단) |
| `/arm/state` | `idle` / 움직이는 중: `moving_support` `moving_done` `moving_run` `moving_policy`(정책이 팔을 씀, D40) `tracking` / 작업 중: `supporting` `holding` `stopped` `error` `offline` |

- 바퀴 잠금과의 관계: 움직이는 중 → 바퀴 전부 막힘, 작업 중 → 다가가기·Nav2 만 막힘 (`mobile_robot_safety/README.md`)

---

## 5. 앞으로 바뀌는 것 (미리 알고 짜기)

| 언제 | 무엇이 | 어떻게 | 팀원 영향 |
|---|---|---|---|
| 다음 순서 2번 (ros2_control, 이유: [`WHY_ROS2_CONTROL.md`](WHY_ROS2_CONTROL.md)) | 2-6 팔 | 소켓 없어짐, `/joint_states`·컨트롤러 토픽·Action 생김. `/arm/state` 는 값 유지 목표 | 팔을 직접 다루던 코드만 |
| 다음 순서 4번 (타입 메시지) | 🟡 전부 | `/mission/request` → Action `Fetch`(진행 상황·취소 표준), `/person/wrists` → `HandFrame`, `/robot/event` → `RobotEvent` | JSON 파싱 부분만 교체 |
| 팀 합의 | 모든 이름 | 네임스페이스 앞붙임, `/robot/status` 추가 (`TEAM_GUIDE.md` 3장) | 이름 앞부분만 |

> 바뀔 때는 이 문서와 `ENGINEERING_LOG.md` 결정 기록을 같이 고치고, 한동안 예전 이름도 같이 받게 해서 팀원 코드가 한 번에 깨지지 않게 합니다.
