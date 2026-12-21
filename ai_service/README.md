# ai_service (5090) — 음성 문장 → 의도 → main_service

```
[5090]
무선 마이크 → 녹음(소리 크기) → Whisper ─┐
텍스트 입력 ─────────────────────────────┴→ 호출어 → 로봇 (없으면 안 보냄)
                                          → 규칙 해석 (바로) ─┐
                                            LLM (Ollama, JSON 스키마 강제, 1.5초) ─┴→ 검증 → VoiceIntent
                                                                                         │ HTTP (localhost)
main_service ◀────────────────────────────────────────────────────────────────────────┘
 ├─ DB 기록
 ├─ link  → 관제 UI (결과·상태)
 └─ agent → 각 모듈에 ROS 로 임무 할당 (factory_interfaces TaskCommand, 결과는 TaskEvent·ModuleState)
```
- **음성은 모바일 로봇만 받음 (12-10 시나리오).** 호출어 `핑키야` 하나 (`config.yaml` `wake_words`, 받아쓰기 변형 포함). 오픈암·조립 셀은 main_service 가 모바일 작업 흐름 안에서 시킴. 모바일이 못 하는 명령이면 unknown
- **LLM 은 번역만.** 무슨 명령인지까지. 어느 칸에 시킬지는 main_service 가 DB·상태로 정함
- **ROS 안 씀.** main_service 에만 HTTP(JSON)로 보냄. 로봇에 직접 보내는 것 없음 ("멈춰"도 의도로 main_service 에 보냄)
- **LLM 이 늦거나(1.5초) 깨지면 규칙 결과로.** 규칙 해석은 모바일 `command_rules.py` 를 가져와 조립 명령을 더한 것
- LLM 결과의 칸 번호·개수는 말에서 직접 읽은 값으로 바꿈 (지어내기 방지)

## VoiceIntent (ai_service → main_service)
`POST <main_url>` (기본 `http://localhost:8090/voice_intent`), `Content-Type: application/json`, 응답 2xx 면 성공
```json
{ "utterance_id": "u-20261210-123000-001", "stamp": 1796873133.0,
  "station_id": "ws1", "module": "mobile", "text": "핑키야, 부품 두 개 가져와",
  "action": "fetch_product", "tool": "", "slot": -1, "area": "", "count": 2,
  "source": "llm", "confidence": 1.0 }
```
| 필드 | 값 |
|---|---|
| `module` | 호출어로 정한 로봇. 지금은 `mobile` 만 (`--module` 시험용으로 `assembly` `openarm`) |
| `text` | 받아 적은 문장 전체 (호출어 포함, 기록용) |
| `action` | `stop` `fetch` `fetch_product` `store` `support` `done` `home` `come` `go` `return` `ask_load` `assemble` `cancel` `unknown` |
| `tool` | `driver` `hammer` `axe` `wrench` / 없음 `""` (fetch_product 에 있으면 "부품 두 개랑 망치 가져와" = 부품 + 공구 한 번에) |
| `slot` | `1` `2` / 없음 `-1` (사람이 말한 경우만) |
| `area` | `workspace` (go, 또는 fetch_product 를 작업장으로) / 없음 `""` |
| `count` | 개수 / 없음 `0` (main_service 가 1로) |
| `source` | `llm` / `rule` (LLM 이 늦거나 틀려서 규칙을 쓴 경우) |
| `confidence` | 1.0 LLM·규칙 같음 · 0.7 LLM 만 · 0.6 규칙만 · 0.0 unknown |
| (디버그) | `rule_action`, `latency_ms`, `llm_error`, `disagree` — main_service 는 무시해도 됨 |

로봇마다 받는 action (`rules.MODULE_ACTIONS`, 오픈암은 담당이 채움):
| module | action |
|---|---|
| mobile | `stop` `fetch` `fetch_product` `store` `support` `done` `home` `come` `go` `return`(반납해) `ask_load`(뭐 실려 있어 → main 이 모바일 스피커로 대답) |
| assembly | `stop` `assemble` `cancel` |
| openarm | `stop` (+ 오픈암 명령) |

main_service(agent) 가 action 을 그 모듈의 `TaskCommand.type` 으로 바꿈 (`ros_ws/src/factory_interfaces/README.md`).
`fetch` 와 `fetch_product` 는 여러 모듈을 잇는 작업 (오픈암 적재·조립 셀 배송) → `ros_ws/src/main_service/README.md`.

## 환경 (5090, 학습 venv 와 따로)
```bash
# LLM 서버 (venv 와 상관없는 별도 프로그램)
curl -fsSL https://ollama.com/install.sh | sh
ollama pull exaone3.5:7.8b      # 기본
ollama pull qwen3:14b           # 비교용 (config 에서 think: false)

# ai_service 전용 venv (텍스트 단계는 pyyaml·pytest 만)
python3 -m venv ~/venvs/ai_service
source ~/venvs/ai_service/bin/activate
pip install -r requirements.txt

# 마이크 단계 (무선 마이크 MATA 를 5090 에 꽂음)
sudo apt install libportaudio2
pip install -r requirements-voice.txt
```

## 실행
```bash
cd ai_service
python tools/fake_main.py &                    # main_service 가 없을 때: 받은 걸 출력만
python -m ai_service --list-mics               # 마이크 목록 (이름에 MATA 가 있는지)
python -m ai_service --mic                     # 마이크로 듣기 → 해석 → 보냄 ("핑키야, 부품 세 개 작업장으로 갖다줘")
python -m ai_service --mic --stt-model small --stt-device cpu   # GPU 가 안 될 때
python -m ai_service                           # 한 줄씩 입력 → 보냄
python -m ai_service --text "핑키야, 망치 가져와"
python -m ai_service --module assembly        # 호출어 없이 한 로봇으로 (시험용)
python -m ai_service --dry-run                 # 보내지 않음
python -m ai_service --no-llm                  # 규칙만
python -m ai_service --eval tests/cases.tsv    # 정답 표: 규칙·LLM 맞는 비율 + LLM 지연
python -m ai_service --eval tests/cases.tsv --model qwen3:14b   # 모델 비교
python -m pytest tests                         # 규칙·검증·대체 시험 (LLM 없이)
```
설정은 `config.yaml` (작업대 id, 모델, 시간 제한, main_service 주소).

## 구조
| 파일 | 하는 일 |
|---|---|
| `ai_service/wake.py` | 호출어 → 로봇, 호출어 뒤 문장. 호출어 없는 '멈춰' (`route`) |
| `ai_service/mic.py` | 마이크 녹음 + faster-whisper 받아쓰기 + 호출어 창 ("핑키야" 뒤 5초). 모바일 팀원 `stt_core.py` 를 가져옴 |
| `ai_service/rules.py` | 규칙 해석 (현장 받아쓰기 오류 단어 포함), 로봇별 가능한 명령 |
| `ai_service/schema.py` | LLM 출력 스키마 (Ollama `format`) + 검증 |
| `ai_service/llm.py` | Ollama 호출, 프롬프트·예시 (LLM_HANDOFF 기준) |
| `ai_service/pipeline.py` | 규칙 → LLM(시간 제한) → 검증 → VoiceIntent |
| `ai_service/sender.py` | main_service 로 HTTP POST |
| `tests/cases.tsv` | 정답 표 (규칙·LLM 같이 잼). 새 오인식이 나오면 여기 한 줄 추가 |

## 마이크 단계 (--mic)
- 모바일 팀원 `mobile_robot_voice/stt_core.py` 의 녹음·받아쓰기를 그대로 씀 (같은 무선 마이크, 실기에서 large-v3-turbo + GPU 로 잘 됨)
- 녹음: 시작 1초 주변 소음 → 3배보다 크면 시작, 0.8초 조용하면 끝, 최대 8초. 마이크는 48 kHz 로 열고 16 kHz 로 바꿈
- Whisper: 한국어, 명령 단어 힌트(`mic.DEFAULT_PROMPT`), 조용할 때 지어내는 문장("시청해주셔서…")은 버림
- 호출어: "핑키야, 부품 …" 한 번에, 또는 "핑키야" 하고 5초(`wake_window`) 안에 명령
- **"멈춰" 하나만은 호출어 없이** → 모바일 stop (main 이 지금 작업·대기 작업 취소). 문장 전체가 멈춰일 때만 ("멈춰 가져와"·"그만"·"정지"·"스톱"은 "핑키야"와 같이). 비상정지가 아님: 말 끝나고 받아쓰기까지 1초쯤 걸림
- 마이크를 이름(`mic_name: MATA`)으로 찾고, 없거나 빠지면 3초마다 다시 찾음
- 이 마이크를 5090 에 꽂으면 모바일 노트북의 stt_node 는 소리를 못 받음 (마이크 하나). 모바일 명령은 main_service 가 보냄
- 결과 안내는 각 모듈(스피커·HMI)에서 (main_service → ai 로 오는 것은 없음)
