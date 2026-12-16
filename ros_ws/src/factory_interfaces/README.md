# factory_interfaces — 팀 공용 메시지

**한 줄 규칙: "모듈 밖에서 누가 읽나?"**
- 서버·관제·다른 모듈이 읽음 → 여기 (`factory_interfaces`)
- 그 모듈 안의 노드끼리만 씀 → 그 모듈의 안쪽 interfaces 패키지 (`assembly_robot_interfaces`, `mobile_robot_interfaces` …)

메시지 하나는 한 곳에만 둡니다. 공용과 안쪽에 같은 내용을 두 번 두지 않습니다.

```
main_service (50) ──TaskCommand──▶ 모듈 agent (assembly 52 · openarm 51 · mobile 53)
        ▲                                   │  안쪽 메시지로 바꿔 실행 (밖으로 안 나감)
        └──── TaskEvent · ModuleState ──────┘  + 모듈 전용 (AssemblyTrayState, /mobile/pose …)
도메인 사이는 domain_bridge, 여기 타입만 통과
```

## 메시지

| 메시지 | 방향 | 토픽 | QoS |
|---|---|---|---|
| `TaskCommand` | 서버 → 모듈 | `/<module>/task/command` | reliable, depth 20 |
| `TaskEvent` | 모듈 → 서버 | `/<module>/task/event` | reliable, depth 50 |
| `ModuleState` | 모듈 → 서버 | `/<module>/state` | reliable, transient_local, depth 1 |
| `AssemblyTrayState` | 조립 → 서버·관제 | `/assembly/tray` | reliable, transient_local, depth 1 |
| `MobileSlotState` | 모바일 → 서버·관제 (칸 확인할 때마다) | `/mobile/slots` | reliable, transient_local, depth 1 |
| (표준) `geometry_msgs/PoseStamped` | 모바일 → 서버·관제 | `/mobile/pose` | — |

`<module>` = `assembly` / `mobile` / `openarm`. 노드 코드에 절대 이름을 박지 말고 이 표를 따릅니다.

## 작업 흐름 (모든 모듈 같음)

```
서버  → TaskCommand{task_id:"c1214152500-102", job_id:"D1", module_id:"assembly", type:"deliver", count:3}
모듈  → TaskEvent ACCEPTED
      → TaskEvent RUNNING  stage:"집기"   progress:0.0
      → TaskEvent RUNNING  stage:"결합"   …
      → TaskEvent SUCCEEDED (또는 FAILED / CANCELED, 끝 상태는 하나)
```
- `task_id` 는 명령마다 다른 기계용 이름 (main 이 켠 시각 + 번호), `job_id` 는 사람 명령 하나 (`D1`).
  "부품 3개 가져와" = D1 → 모바일 go_area · 조립 deliver · 모바일 come_to_person 세 명령이 각자 task_id, job_id 는 다 `D1`.
  화면·로그에는 job_id 를 보여 주고, 이벤트 짝짓기·취소 대상은 task_id 로
  (job_id: D 부품 배달 · A 조립 · TB 공구 가져오기 · TS 공구 넣기 · H 받쳐 주기 · C 이리 와 · R 복귀 · G 장소 이동)
- 모르는 `type` → 바로 `REJECTED` (message 에 이유)
- 같은 `task_id` 가 다시 오면 다시 실행하지 않음 (네트워크 재전송 대비)
- `TaskCommand` 는 지난 메시지를 남기지 않음(volatile) → 보내는 쪽은 그 토픽 구독자가 붙은 걸 확인하고 보내고 (`get_subscription_count`),
  ACCEPTED 가 안 오면 같은 task_id 로 다시 보냄 (모듈이 중복은 무시)
- 취소: `TaskCommand{type:"cancel", target_task_id:"c1214152500-102"}` — 아직 시작 안 한 부분은 취소, 이미 하던 동작은 안전한 데까지 마치고 끝

## TaskCommand.type (모듈별)

| 모듈 | type | 쓰는 필드 |
|---|---|---|
| 공통 | `cancel` | `target_task_id` |
| assembly | `assemble` | `count` (0 = 1개) |
| assembly | `deliver` — 완성품 칸에서 꺼내 도킹한 모바일 트레이에 놓기 (SUCCEEDED = 적재 완료) | `count` (0 = 1개) |
| mobile | `fetch_tool` · `store_tool` · `support_tray` · `confirm` · `arm_home` · `come_to_person` · `go_area` | `tool` · `slot` · `area` (`docs` 의 VOICE_LLM_DESIGN 5-1) |
| mobile | `go_area` 의 `area`: `assembly` (조립 셀 앞 도킹) · `openarm` (오픈암 앞 도킹) — SUCCEEDED = 도킹 완료 | `area` |
| openarm | `load_tool` — 공구를 꺼내 도킹한 모바일의 칸에 싣기 (SUCCEEDED = 적재 완료) | `tool` · `slot` (main_service 가 빈 칸으로 정함, -1 = 오픈암이 정함) |

여러 모듈을 잇는 작업 (main_service 가 순서대로 시킴, `ros_ws/src/main_service/README.md`):
```
부품 N개: mobile go_area(assembly) → assembly deliver(N) → mobile come_to_person
공구:     실려 있으면 mobile fetch_tool(tool, slot)
          없으면 mobile go_area(openarm) → openarm load_tool(tool, slot) → mobile fetch_tool(tool, slot)
```
`deliver`·`load_tool`·`go_area` 의 area 값은 main_service 쪽 제안 (12-10). 모듈 담당이 이름을 바꾸면 main_service 설정과 이 표를 같이 바꿈

## 바꿀 때 규칙
- **필드 추가만.** 지우거나 이름·뜻을 바꾸지 않음
- 바꾸면 **팀 전체가 pull·빌드** (서버·모든 모듈 PC). Jazzy 는 타입이 다르면 그 토픽 통신이 끊김
- 안쪽에서만 쓰는 값은 여기 넣지 않음 (자주 바뀌는 건 안쪽 패키지로)

## 음성 명령은?
ai_service(5090)는 ROS 를 쓰지 않고 main_service 에 HTTP(JSON)로만 보냅니다 → `ai_service/README.md` 의 VoiceIntent.
main_service 가 그걸 보고 `TaskCommand` 를 만듭니다. 그래서 VoiceIntent 는 이 패키지에 없습니다.
