# mobile_robot_voice — 말하기 (스피커)

12-19 부터 **듣기는 메인 서버(5090 `ai_service`, MATA 무선 마이크)만** 합니다. 노트북은 마이크를 쓰지 않습니다.

```
5090: 마이크 → Whisper → 호출어 "핑키야" → 해석 → main_service → TaskCommand → (브리지) → 노트북 mobile_robot_link
5090: main_service 대답 → /robot/say (브리지 50→53) → 노트북 tts_node → 스피커
```

| 노드 | 하는 일 |
|---|---|
| `tts_node` | `/robot/say` (std_msgs/String) 를 읽어 말함. `engine:=edge` (자연스러운 음성, 인터넷 필요, 문장 캐시) / `espeak` (오프라인) |

```bash
pip install -r ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_voice/requirements.txt   # mobile_robot venv
ros2 launch mobile_robot_voice tts.launch.xml
ros2 topic pub --once /robot/say std_msgs/msg/String "{data: '안녕하세요'}"
```

예전 노트북 듣기(`stt_node`·`command_node`·`command_rules`)는 12-19 에 지움 (git 기록에 있음).
`command_rules.py` 는 5090 `ai_service/rules.py` 로 옮겨져 거기서 씀.
