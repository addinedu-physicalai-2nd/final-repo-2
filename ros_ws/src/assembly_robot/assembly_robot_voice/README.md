# assembly_robot_voice — 조립 셀 안내 음성

조립 셀 노트북 스피커로 진행 상황을 말해 준다. 도메인 52 안에서만 돌고 main_service 와는 상관없음.
모바일 `mobile_robot_voice/tts_node.py` 와 같은 방식 (`/robot/say` 문장 → edge-tts, 인터넷 없으면 espeak-ng).

```
mission_node ── /mission/event · /mission/state (JSON) ──▶ announcer_node ── /robot/say ──▶ tts_node ──▶ 스피커
```

| 언제 | 말 |
|---|---|
| 조립 시작·끝 (서버 명령 n개는 묶어서 한 번) | 조립 3개 시작할게요 / 조립 3개 다 했어요 / …개 성공, …개 실패예요 |
| 배달 시작·끝 | 완성품 3개 실을게요 / 다 실었어요 / 실패·취소 |
| 멈춤·확인 | 정지했어요. 재개하거나 취소해 주세요 / 확인이 필요해요 … / 다시 시작할게요 / 오류가 났어요 … |
| 칸 상태 | 소켓이 없어요, 플러그가 없어요, 완성품 칸이 다 찼어요 (대기 들어갈 때) / 소켓·플러그가 한 개 남았어요 |

문장은 `assembly_robot_voice/announce.py` 의 `SAY` 표만 고치면 됨. **'멈춰' 는 넣지 말 것** (5090 마이크가 호출어 없이 받는 유일한 말 → 모바일이 멈춤. 시험이 막음)

## 설치 (조립 셀 노트북, 처음 한 번)
```bash
sudo apt install mpg123 espeak-ng        # 재생기 + 오프라인 예비
sudo apt install pipx && pipx install edge-tts   # 시스템 파이썬·il_venv 와 섞이지 않게 따로 (~/.local/bin/edge-tts)
```
`ros2 launch` 하는 터미널의 PATH 에 `~/.local/bin` 이 있어야 edge-tts 를 찾음 (`pipx ensurepath` 한 번).
처음 말하는 문장은 인터넷으로 만들고 `~/.cache/assembly_tts` 에 저장 → 다음부터는 인터넷 없이 바로.

## 실행
`assembly.launch.xml` 이 같이 켬. 끄기 `voice:=false`, 오프라인 기계음 `tts_engine:=espeak`.
따로: `ROS_DOMAIN_ID=52 ros2 launch assembly_robot_voice voice.launch.xml`
말만 시험: `ROS_DOMAIN_ID=52 ros2 topic pub --once /robot/say std_msgs/msg/String "{data: '조립 다 했어요'}"`

## 시험
`python3 -m pytest test` (ROS 없이: 묶기·멈춤·대기·칸 상태 문장)
