# mobile_robot_voice

빅핑키 음성 명령 패키지. 로봇 위 노트북에서 실행합니다 (ROS_DOMAIN_ID 52).

다른 세션·다른 AI에게 넘길 때는 [docs/HANDOFF_voice.md](../docs/HANDOFF_voice.md)를 먼저 읽게 하세요.

## 1. 설치 (노트북에서 한 번)
이 프로젝트 전용 venv `~/venvs/mobile_robot`을 씁니다. `--system-site-packages`는 ROS 2(rclpy)와 시스템 numpy를 venv 안에서 쓰기 위한 옵션입니다.
`~/.local`에 같은 패키지가 있으면 venv가 그걸 대신 써 버리니, `pip install --user`로는 설치하지 않습니다.
```bash
sudo apt install -y libportaudio2 python3-venv
python3 -m venv --system-site-packages ~/venvs/mobile_robot
source ~/venvs/mobile_robot/bin/activate
pip install -r ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_voice/requirements.txt
pip install -r ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_voice/requirements-gpu.txt   # GPU 쓸 때만
```

## 2. 빌드
venv를 켠 상태에서 `python -m colcon`으로 빌드해야 실행 파일이 venv의 파이썬을 씁니다.
```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws
python -m colcon build --packages-select mobile_robot_voice
source install/setup.bash
```
이렇게 빌드하면 `ros2 run`할 때는 venv를 켜지 않아도 됩니다.

## 3. STT 단독 테스트 (ROS 없이)
```bash
ros2 run mobile_robot_voice stt_test --list          # 마이크 번호 확인
ros2 run mobile_robot_voice stt_test --mic 3         # 번호 생략하면 기본 마이크
ros2 run mobile_robot_voice stt_test --mic 3 --device cuda --model large-v3-turbo   # GPU
```
처음 실행 때 Whisper 모델을 내려받습니다 (인터넷 필요, small ≈ 470 MB).
느리면 `--model base`, 인식이 부족하면 `--model medium`.

호출어 테스트: `--wake`를 붙이면 "핑키야"로 시작한 명령만 통과합니다.
```bash
ros2 run mobile_robot_voice stt_test --mic 10 --wake
```
- "핑키야, A구역으로 가" → `A구역으로 가`
- "핑키야" 하고 5초 안에 "A구역으로 가" → `A구역으로 가`
- 호출어 없이 한 말 → 무시

## 4. ROS 2 노드
```bash
ros2 launch mobile_robot_voice stt.launch.xml mic_name:=MATA      # 기본: GPU + large-v3-turbo, 마이크는 이름으로
ros2 launch mobile_robot_voice stt.launch.xml mic_name:=MATA device:=cpu model:=small   # GPU 없을 때
ros2 topic echo /voice/command   # 다른 터미널에서 확인
```

| 토픽 | 내용 |
|---|---|
| /voice/text | 들린 문장 전부 (디버깅용) |
| /voice/command | 호출어를 들은 명령만, 호출어는 뗀 문장 |

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| model | small (런치: large-v3-turbo) | Whisper 모델 크기 |
| device | cpu (런치: cuda) | cpu 또는 cuda |
| require_wake | true | 호출어가 있어야 /voice/command로 보냄 |
| wake_window | 5.0 | "핑키야"만 말한 뒤 명령을 기다리는 시간(초) |
| mic_device | -1 | 마이크 번호 (-1 = 기본). USB 를 뺐다 꽂으면 번호가 바뀜 |
| mic_name | (없음) | 마이크 이름 일부 (예: `MATA`). 있으면 번호보다 우선. **권장** |
| start_ratio | 3.0 | 주변 소음의 몇 배부터 말로 볼지 |
| silence_sec | 0.8 | 이만큼 조용하면 문장 끝 |
| max_sec | 8.0 | 한 문장 최대 길이 |
| prompt | (이동 명령 예시) | 인식 힌트 문장 |

## 5. 말하기 (TTS) 노드
`/robot/say`(std_msgs/String)로 들어온 문장을 노트북 스피커로 읽습니다. 예: 팔 작업 중에 "이리 와" → "작업 중이에요 …"
```bash
# [노트북] 처음 한 번 설치
sudo apt install mpg123 espeak-ng
source ~/venvs/mobile_robot/bin/activate && pip install edge-tts

ros2 launch mobile_robot_voice tts.launch.xml                  # 기본: edge-tts (자연스러운 음성, 인터넷 필요)
ros2 launch mobile_robot_voice tts.launch.xml engine:=espeak   # 인터넷 없을 때 (기계음)
ros2 topic pub --once /robot/say std_msgs/msg/String "{data: '안녕하세요, 핑키예요.'}"   # 시험
```
- edge-tts로 한 번 만든 문장은 `~/.cache/vicpinky_tts`에 저장돼서, 다음부터는 인터넷 없이 바로 나옵니다
- edge-tts가 실패하면(인터넷 끊김 등) 자동으로 espeak-ng로 읽습니다
- 목소리 바꾸기: `voice:=ko-KR-InJoonNeural` (남성)

## 6. 명령 해석 노드 (`command_node`)
`/voice/command`("핑키야" 뒤의 말)를 해석해서 기능을 부르고, 결과를 `/robot/say`로 말합니다. 규칙은 `command_rules.py` (나중에 LLM으로 바꿔도 출력 형식 `{"action", "target"}`은 같게).

| 말 | 동작 |
|---|---|
| 받쳐줘 | `/arm/support` → "네, 트레이 받쳐 드릴게요." |
| 됐어 | 임무가 기다리는 중이면 `/mission/request` confirm, 아니면 `/arm/done` → "네, 트레이 정리할게요." |
| 이리 와 | `/person/select` → `/follow/enable true` → "네, 손 들어 주신 분께 갈게요." |
| 멈춰 | `/robot/stop_lock true`(바퀴 전부 막음) + `/follow/enable false` + `/arm/stop` (+ 임무 취소) → "멈출게요." |
| ○○ 가져와줘 | `/mission/request` fetch → 임무 노드가 지휘 (mobile_robot_mission) |
| ○○으로 가 | 아직 맵이 없어서 "갈 수 없어요"만 (Nav2 연결 자리) |
| 그 밖 | "잘 못 알아들었어요." |

거절(팔 작업 중 등)은 각 노드가 직접 이유를 말합니다.

```bash
# [노트북] 음성 전체 한 번에: 듣기 + 해석 + 말하기
ros2 launch mobile_robot_voice voice.launch.xml mic_name:=MATA
# 마이크 없이 시험
ros2 run mobile_robot_voice command_node
ros2 topic pub --once /voice/command std_msgs/msg/String "{data: '이리 와'}"
```

## 마이크가 없거나 빠졌을 때
stt_node 는 죽지 않고 3초마다 마이크를 다시 찾습니다 (꽂으면 자동 연결, 중간에 빠져도 다시 연결).
번호는 바뀔 수 있으니 이름으로 지정하세요: `ros2 run mobile_robot_voice stt_test --list`로 이름 확인 → `mic_name:=MATA` (이름 일부)
