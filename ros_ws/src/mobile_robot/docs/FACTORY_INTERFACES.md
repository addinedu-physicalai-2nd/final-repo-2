# 공용 메시지(factory_interfaces) 구조 제안 — 팀 확인용

> 작성 2026-12-10 · 모바일 모듈 담당 이준엽 · 근거: 독립 에이전트 2명 교차 검증 (선택지 순서 섞음), 결정 기록 `docs/ENGINEERING_LOG.md` D62
> 팀원 안(`factory_interfaces/msg`: 공통 ModuleState·TaskCommand·TaskEvent + 모듈 전용 AssemblyTrayState·MobilePose·OpenarmToolState)과 **같은 구조**입니다.
> 이 문서는 그 구조에 "무엇을 어디에 넣나" 규칙을 붙인 것입니다.

## 1. 한 줄 규칙
**"로봇(모듈) 밖에서 누가 읽나?"**
- 서버·관제·다른 모듈이 읽으면 → **공용 `factory_interfaces`** (팀 저장소에 하나)
- 그 모듈 안의 노드끼리만 쓰면 → **그 모듈의 안쪽 interfaces 패키지** (이미 있음)

메시지 하나는 **한 곳에만** 삽니다. 공용과 안쪽에 같은 내용을 두 번 두지 않습니다.

## 2. 구조
```
팀 저장소 ros_ws/src/
├─ factory_interfaces/              ← 공용 (모든 컴퓨터가 같은 버전을 빌드)
│  ├─ msg/ModuleState.msg           ┐
│  ├─ msg/TaskCommand.msg           ├ 공통: 세 모듈이 같은 모양으로 씀
│  ├─ msg/TaskEvent.msg             ┘
│  ├─ msg/AssemblyTrayState.msg     ┐
│  ├─ msg/MobilePose.msg (*)        ├ 모듈 전용이지만 "밖에서 읽는 것"
│  └─ msg/OpenarmToolState.msg      ┘
├─ mobile_robot_interfaces/         ← 모바일 안쪽 (RunPolicy·ArmRun·ArmWaypoint·PersonTarget)
├─ assembly_robot_interfaces/       ← 조립 안쪽 (ArmMove·PolicyRun·DetectSlots)
└─ (openarm 안쪽 액션이 있으면 openarm_*_interfaces)
```
(*) 위치는 표준 `geometry_msgs/PoseStamped` 로 충분하면 새로 만들지 않아도 됨 (2-3 확인할 것).

```mermaid
flowchart TB
  GUI["관제 GUI (웹)"] --- MAIN["main_service (도메인 50)"]
  MAIN <-->|"공용 타입만 (domain_bridge)"| A1["mobile agent (53)"]
  MAIN <-->|"공용 타입만"| A2["openarm agent (51)"]
  MAIN <-->|"공용 타입만"| A3["assembly agent (52)"]
  A1 -->|"안쪽: RunPolicy·ArmRun"| P1["정책·팔 노드"]
  A3 -->|"안쪽: ArmMove·PolicyRun"| P3["정책·팔 노드"]
```

## 3. 어떤 메시지가 어디에 사나
| 메시지 | 누가 → 누구 | 사는 곳 |
|---|---|---|
| TaskCommand ("드라이버 가져와") | 서버 → 모듈 | 공용 |
| TaskEvent ("잡는 중" / "끝남" / "실패") | 모듈 → 서버 | 공용 |
| ModuleState ("대기 중" / "작업 중" / "오류") | 모듈 → 서버 | 공용 |
| AssemblyTrayState (트레이 칸 상태) | 조립 → 서버·관제 | 공용 (모듈 전용) |
| RunPolicy (정책 노드야, 1번 칸 잡아) | 모바일 미션 → 모바일 정책 노드 | 모바일 안쪽 |
| ArmWaypoint (팔아, 이 관절값으로) | 모바일 미션 → 모바일 팔 노드 | 모바일 안쪽 |
| ArmMove (왼팔 소켓 집어) | 조립 미션 → 조립 팔 노드 | 조립 안쪽 |

## 4. 흐름 예: "드라이버 가져와"
```
① 서버 → /mobile/task/command   factory_interfaces/TaskCommand
   { task_id: "t-0142", module_id: "mobile", type: "fetch_tool", tool: "driver", slot: 1 }
② mobile agent 안에서 안쪽 메시지로 나눔 (밖으로 안 나감)
   RunPolicy{grasp, driver, 1} → 정책 노드 / ArmRun → 팔 노드
③ 모바일 → /mobile/task/event   factory_interfaces/TaskEvent
   { task_id: "t-0142", module_id: "mobile", state: RUNNING, stage: "grasping" } … → SUCCEEDED
```
agent 는 **통역사**: 서버의 공용 메시지를 받아 안쪽 메시지로 바꾸고, 결과를 다시 공용 메시지로 바꿔 보냅니다.
관제 GUI 는 공용 메시지만 보면 세 모듈을 같은 모양으로 그릴 수 있습니다.

## 5. 왜 다 공용에 넣지 않나
- 안쪽 메시지는 자주 바뀝니다. 예: 12-09 모바일이 넣어줘 기능을 만들며 RunPolicy 에 `receive`·`check` 를 추가.
  안쪽이면 모바일만 다시 빌드. **공용이었다면 서버·조립·오픈암 컴퓨터까지 전부 pull·빌드** 해야 하고,
  한 대라도 빠지면 ROS 2 Jazzy 가 타입이 다르다고 보고 **통신이 끊깁니다** (쓰지도 않는 메시지 때문에).
- 공용은 적고, 거의 안 바뀌어야 합니다. 바꿀 땐 **필드 추가만** (지우거나 뜻 바꾸기 금지) + 팀 전체가 같이 빌드.

## 6. 기업·오픈소스도 이렇게 함
| 사례 | 하는 방식 |
|---|---|
| Autoware (자율주행) | 메시지를 3층으로 나눔: 바깥 시스템용 `autoware_adapi_msgs` / 컴포넌트 사이 `autoware_msgs` / 컴포넌트 안쪽 `autoware_internal_msgs` |
| Open-RMF (여러 회사 로봇을 한곳에서 관리) | 서버는 "작업 종류 + 내용" 공용 봉투만 보냄, 로봇별 의미는 각 로봇 쪽 어댑터가 해석. 문·엘리베이터 상태 같은 장치별 타입도 공용 저장소에 둠 |
| Nav2 · MoveIt · ros2_control | 로봇 **안쪽** 기능은 각자 typed 액션 (NavigateToPose, MoveGroup, FollowJointTrajectory) |

링크: docs.autoware.org (design/autoware-architecture-v1/interfaces), github.com/open-rmf/rmf_internal_msgs, github.com/open-rmf/rmf_api_msgs

## 7. 팀이 정할 것 (확인 부탁)
1. **안쪽 액션(RunPolicy·ArmMove·PolicyRun 등)은 공용에 넣지 않는다** — 동의?
2. **공통 메시지 세 개에 `module_id` 필드** 넣기 (토픽 namespace 와 같이. 서버에서 여러 모듈이 섞일 때·DB 기록용).
3. **작업 결과·취소**: TaskEvent 에 `task_id`·상태(ACCEPTED/RUNNING/SUCCEEDED/FAILED/CANCELED/REJECTED) 넣기 + 취소는 서비스 하나(CancelTask)?
4. **MobilePose**: 표준 `geometry_msgs/PoseStamped`(토픽 `/mobile/pose`)로 충분한지.
5. **서버 ↔ 모듈을 액션으로 할지, 토픽(command/event)+서비스(cancel)로 할지** — domain_bridge 가 액션을 중계하는지 먼저 확인 (확인 전에는 토픽 방식이 안전).
6. 토픽 이름은 `/<module>/...` (예: `/mobile/task/command`). 노드 코드에 절대 이름("/mission/...") 금지, launch 에서 namespace.
7. 모르는 `type` 의 명령을 받으면 모듈이 바로 REJECTED, 같은 `task_id` 가 다시 오면 한 번만 실행.
