# 음성·LLM 기둥 설계 (5090 ai_service) — 팀 공용

> 작성 2026-12-10 · 모바일 모듈 담당 이준엽 · 근거: 독립 에이전트 2명 교차 검증 (선택지 순서 섞음, 결론 Q1~Q6 모두 같음),
> 팀이 이미 정한 것(서버의 LLM 이 응답 없으면 규칙으로, 공용 메시지 `factory_interfaces`).
> 모바일 명령 세부(받아쓰기 오류 표·시험 문장)는 `LLM_HANDOFF.md`, 공용 메시지 구조는 `FACTORY_INTERFACES.md`.

> **12-10 11:42 갱신 — 최종 구성: 마이크 수신기는 5090 에 꽂힘.** 지금 모바일 노트북에 꽂힌 마이크(MATA)·노트북 Whisper 는 **시험용**이고,
> 팀 시스템에 들어가면 받아쓰기·호출어·멈춰 검사·규칙 대체를 모두 5090 ai_service 로 옮깁니다. 아래 0~4장은 이 최종 구성 기준입니다.
> (처음 판의 '작업대 노트북이 받아쓰기' 안은 7장 맨 끝에 기록으로만 남김)

## 0. 한 장 요약
```mermaid
flowchart LR
  MIC["마이크 수신기"] --> AI["5090 ai_service<br/>호출어·Whisper<br/>멈춰 먼저 검사<br/>LLM (1.5초 넘으면 규칙)"]
  AI -->|"VoiceIntent (LLM 또는 규칙)"| MAIN["main_service<br/>DB로 칸·로봇 결정"]
  MAIN -->|"TaskCommand"| AG["모듈 agent<br/>mobile·openarm·assembly"]
  AG -->|"TaskEvent·ModuleState"| MAIN
  AI -.->|"멈춰: LLM·main_service 안 거침"| AG
```
- **LLM 은 "무엇을"만** (action·공구·장소). **어느 칸·어느 로봇은 main_service 가 DB·상태로** 정함.
- **멈춰는 LLM 을 안 거침.** ai_service 가 받아 적자마자 로봇에 바로 보냄.
- **LLM 이 느리거나 이상해도 동작.** ai_service 안의 규칙 해석(`command_rules.py`)이 같은 형식을 만듦.
- **5090 이 통째로 꺼지면 음성은 전부 멈춤** (귀가 서버에 있음) → 하드웨어 정지 수단(12V 차단 등)을 시연에 따로 둠.

## 1. 결정과 이유
| # | 질문 | 결정 | 이유 (업계 근거) |
|---|---|---|---|
| Q1 | 받아쓰기(STT)는 어디서? | **5090** (마이크 수신기가 5090 에 꽂힘). 호출어 "핑키야"·VAD·Whisper large-v3-turbo 를 ai_service 안에서 | 귀가 있는 곳에서 바로 받아 적는 게 가장 짧음. 단 5090 은 모방학습 학습과 GPU 를 같이 씀 → 시연 중엔 학습을 멈추고, LLM 이 늦으면 규칙으로 |
| Q2 | LLM 결과는 누구에게? | **main_service 하나에만** → main_service 가 모듈에 TaskCommand | 칸 DB·로봇 상태·task_id 를 아는 곳은 main_service 뿐. 명령을 내리는 곳이 둘이면 같은 공구를 두 로봇이 가지러 감 |
| Q3 | "멈춰"는? | **ai_service 가 받아 적자마자 규칙으로 먼저 잡아 로봇에 바로** (LLM·main_service 안 거침), main_service 엔 알림만. 호출어 없이도 받기 권장 | 서버가 멈춰도 정지는 돼야 함. 잘못 멈추는 비용은 작음. **음성 멈춰는 비상정지가 아님** → 하드웨어 정지 버튼(12V 차단 등) 따로 (ISO 13850). 팔은 힘을 빼지 않고 그 자리 유지 |
| Q4 | LLM 출력은? | **JSON 스키마로 출력을 강제** (constrained decoding). action·공구는 enum, 공구 목록은 DB 에서. 검증 2번 (ai_service, main_service) | 프롬프트로만 JSON 을 부탁하면 가끔 형식이 깨짐. vLLM·Ollama·llama.cpp 모두 스키마 강제 지원 |
| Q5 | 어느 모듈·어느 칸? | action 으로 모듈 종류, **작업대(station_id)·ModuleState 로 실제 로봇**, 공구 → 칸은 **DB 조회**. 사람이 칸 번호를 말한 경우만 그 번호 | SayCan 처럼 LLM 은 후보만, 실제 가능 여부는 로봇·DB 가 판단. LLM 이 칸 번호를 지어내지 않게 |
| Q6 | 누가 무엇을? | 아래 4장 | — |

서빙 권장 (데모 1주): **Ollama** (`format` 에 JSON 스키마, temperature 0, 필요할 때만 GPU 사용 → 학습과 나눠 쓰기 쉬움) + 한국어 되는 7~14B 양자화 모델.
vLLM 은 GPU 메모리를 미리 크게 잡으므로 쓰면 `gpu_memory_utilization` 을 낮게. 시연 중엔 5090 학습을 멈추는 것을 권장.

지연 목표 (실측 필요): STT 0.3~1초 + LLM 1초 이하 (**1.5초 넘으면 규칙**) + 전달 0.2초 → 말 끝나고 3초 안에 로봇이 움직임.

## 2. 계약 (이것만 맞추면 각자 따로 개발 가능)
### 2-1. ai_service 안의 순서 (한 프로그램)
```
마이크 → 호출어 → Whisper → ① "멈춰"? → 로봇에 바로 /<module>/stop
                           ② LLM (JSON 스키마 강제, 1.5초 제한) → 실패·느림·unknown 이면 규칙 해석(command_rules.py)
                           ③ VoiceIntent 발행 → main_service
```
- ai_service 는 ROS 노드 하나(rclpy)로 VoiceIntent·stop 을 냄. LLM 서빙(Ollama)은 같은 컴퓨터의 별도 프로세스, ai_service 가 HTTP 로 부름.
### 2-2. LLM 출력 스키마 (ai_service 가 강제)
```json
{ "type": "object", "required": ["action"],
  "properties": {
    "action": { "enum": ["stop","fetch","store","support","done","home","come","go",
                         "assemble","pause","resume","unknown"] },
    "tool":   { "enum": ["driver","hammer","axe", null] },
    "slot":   { "enum": [1, 2, null] },
    "area":   { "type": ["string","null"] },
    "confidence": { "type": "number" } } }
```
(action 목록의 assemble·pause·resume 은 조립 예시 — 오픈암·조립 담당이 자기 명령을 채움, 5장.)
### 2-3. ai_service → main_service (ROS, factory_interfaces 에 하나 추가)
```
# factory_interfaces/msg/VoiceIntent.msg
string utterance_id
string station_id      # 어느 작업대 마이크
string text            # 받아 적은 문장 (기록용)
string action
string tool            # "" = 없음
int32  slot            # -1 = 말하지 않음 (main_service 가 DB 로 정함)
string area
string source          # "llm" | "rule"
float32 confidence
```
### 2-4. main_service → 모듈: `factory_interfaces/TaskCommand` · 모듈 → main_service: `TaskEvent`·`ModuleState` (`FACTORY_INTERFACES.md`)
### 2-5. 멈춰: ai_service → `/<module>/stop` (Bool 또는 Trigger, reliable) — 그 작업대 모듈에 바로. "다 멈춰"는 모든 모듈.

## 3. 예: "핑키야, 드라이버 가져와"
1. 5090 ai_service: 호출어 → Whisper "드라이버 가져와" → 멈춰 아님 → 규칙 결과 `{fetch, driver}` 미리 만들어 둠.
2. ai_service → Ollama (스키마 강제) → `{action:"fetch", tool:"driver"}` (0.8초). 1.5초 안에 안 오면 규칙 결과.
3. ai_service → main_service: `VoiceIntent{station_id:"ws2", action:"fetch", tool:"driver", slot:-1, source:"llm"}`
4. main_service: DB → 드라이버는 **1번 칸**, mobile 은 대기 중 → `TaskCommand{task_id:"t-17", module_id:"mobile", type:"fetch_tool", tool:"driver", slot:1, station_id:"ws2"}` (50 → 53).
5. mobile agent: `TaskEvent` ACCEPTED → RUNNING("grasping") → SUCCEEDED. main_service 가 DB 갱신, "가져왔어요" 말하기.
- 공구가 DB 에 없거나 두 군데면: main_service 가 `TaskEvent REJECTED(clarify)` → 되물음.

## 4. 누가 무엇을 만드나
| 담당 | 만들 것 |
|---|---|
| **ai_service (5090 담당 팀원)** | 마이크 수신·호출어·Whisper, 멈춰 먼저 처리, LLM 서빙(Ollama 권장)·스키마 강제·검증, 1.5초 넘으면 규칙, `VoiceIntent`·stop 발행, TTS(또는 각 모듈 스피커로) |
| **모바일 담당 (넘겨줄 것)** | 지금 시험용으로 노트북에서 도는 호출어·Whisper·규칙 해석 코드(`mobile_robot_voice`: stt_core·command_rules)와 현장 오인식 표(`LLM_HANDOFF.md`)를 ai_service 로 옮길 수 있게 정리 |
| **main_service 담당** | `VoiceIntent` 받기 → 검증 → DB 로 칸 → 모듈 선택 → `TaskCommand`, `TaskEvent` 모아 상태·DB 갱신, 되물을 땐 ai_service 에 말할 문장 |
| **각 모듈 agent** | `TaskCommand` 실행·모르는 type 은 REJECTED, `TaskEvent`·`ModuleState` 발행, `/<module>/stop` 을 어떤 상태에서든 최우선 (팔은 힘 유지) |
| **공용** | `factory_interfaces` 에 `VoiceIntent.msg` 추가, domain_bridge 에 VoiceIntent·stop 토픽 추가 |

## 5. 음성 명령 총정리
### 5-1. 모바일 (확정, 지금 동작함 — 규칙 해석기 `command_rules.py` 와 같음)
| 말 (예) | action | 필드 | main_service → TaskCommand.type |
|---|---|---|---|
| 멈춰 · 스톱 · 정지 · 그만 | `stop` | — | (TaskCommand 아님: ai_service 가 `/mobile/stop` 직접) |
| 드라이버 가져와 · 망치 줘 · 도끼 가져다줘 | `fetch` | tool | `fetch_tool` (칸은 DB) |
| 이거 1번 칸에 넣어줘 · 2번 칸에 갖다 놔 · 드라이버 넣어 줘 | `store` | slot 또는 tool | `store_tool` (tool 만 말하면 칸은 DB) |
| 받쳐줘 | `support` | — | `support_tray` |
| 됐어 · 다 했어 | `done` | — | `confirm` (지금 하던 일 마무리: 트레이 정리 / 멈춘 뒤 제자리에 넣기) |
| 제자리로 · 원위치 · 홈으로 | `home` | — | `arm_home` |
| 이리 와 · 여기로 와줘 | `come` | — | `come_to_person` (station_id 의 손 든 사람) |
| A구역으로 가 | `go` | area | `go_area` (지도 생기면) |
- 공구 id: `driver`·`hammer`·`axe` (모바일 칸에 들어가는 공구, 지금 1번 = 드라이버, 2번 = 망치 — 실제는 DB).
- "됐어"·"제자리로"·"멈춰" 는 **그 작업대에서 지금 일하는 모듈**에 가는 말 (main_service 가 station_id·ModuleState 로 고름).
### 5-2. 오픈암·조립 (각 담당이 채울 자리)
| 말 (예) | action | 필드 | 담당 |
|---|---|---|---|
| (예) 조립 시작 · 하나 만들어 | `assemble` | — | 조립 |
| (예) 잠깐 · 다시 해 | `pause` · `resume` | — | 조립 |
| (오픈암 명령) | | | 오픈암 |

## 6. 위험과 대비
- 5090 학습과 LLM 이 GPU 를 같이 쓰면 지연·메모리 부족 → 1.5초 규칙 대체가 막아 줌, 시연 중엔 학습 멈춤.
- Whisper 가 공구 이름을 틀리게 받아 적음 ("망치가 좋아") → Whisper 초기 프롬프트에 공구 단어 + LLM·규칙 양쪽 예시 (`LLM_HANDOFF.md` 5장).
- 음성 멈춰를 비상정지로 오해 → 하드웨어 정지 따로 시연에 둠.
- domain_bridge 에서 토픽 누락·QoS 불일치 → VoiceIntent·stop·TaskCommand·TaskEvent 를 브리지 설정에 명시하고 시험.

## 7. 팀이 정할 것
1. 마이크 수신기가 하나(작업대 공용)면 "어느 작업대에서 한 말인지"(station_id)를 어떻게 알지 — 작업대마다 마이크·수신기 채널, 말로 ("2번 작업대"), 또는 시연은 작업대 하나로.
2. 멈춰 범위: 그 작업대 모듈만 vs 전체 (`/factory/stop`). 기본안: 그 작업대, "다 멈춰"는 전체.
3. 서빙: Ollama vs vLLM, 모델 이름 (한국어 7~14B).
4. 오픈암·조립 명령 목록 (5-2), TaskCommand.type 이름 확정.

> 기록: 처음 판(12-10 11:30)은 '작업대 노트북이 받아쓰기·규칙, 5090 은 LLM 번역만' 이었음. 마이크 수신기가 5090 으로 가는 최종 구성이라
> 받아쓰기·규칙 대체를 5090 ai_service 안으로 옮김. "LLM 은 번역기, 명령은 main_service, 멈춰는 LLM 앞에서 바로" 는 그대로.

## 출처
Home Assistant 호출어·Assist 파이프라인: home-assistant.io/voice_control/about_wake_word, developers.home-assistant.io/docs/voice/pipelines ·
Ollama 구조화 출력: docs.ollama.com/capabilities/structured-outputs · vLLM: docs.vllm.ai (features/structured_outputs) ·
llama.cpp 문법: github.com/ggml-org/llama.cpp (grammars) · SayCan: arxiv.org/abs/2204.01691 · NASA-JPL ROSA: github.com/nasa-jpl/rosa ·
비상정지: ISO 13850, controldesign.com/articles/2021/standards-and-options-for-e-stops
