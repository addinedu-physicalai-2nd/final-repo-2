# mobile_robot_voice 인계 문서 (음성 명령 / STT)

마지막 갱신: 2026-11-25 (받쳐줘 추가) · 담당: 이준엽 (GitHub `JunYeoby`)

> 모듈 전체 인수인계는 [`docs/NEXT_SESSION.md`](../docs/NEXT_SESSION.md) 를 먼저 본다 (2026-12-02). 이 문서는 음성 부분 기록.

이 문서는 다른 세션의 AI가 음성 부분 작업을 바로 이어받을 수 있게 정리한 것이다.
코드보다 이 문서를 먼저 읽고, 세부는 `stt_core.py`, `stt_node.py`, `README.md`를 본다.

---

## 0. 작업 규칙 (사용자 요청)
- 존댓말로, 짧고 직관적으로 설명한다. 틀리면 사용자가 바로 지적하니 정정은 그대로 받아들인다.
- **커밋 작성자는 `JunYeoby <leeswallow7277@icloud.com>`**. `Co-Authored-By: Claude` 같은 줄을 넣지 않는다 (GitHub Contributors에 Claude가 뜨지 않게).
- 터미널 명령을 줄 때 **어디서 실행하는지 표시**한다: `[노트북]` / `[빅핑키]` (`ssh vic1`) / `[5090 서버]` (`ssh gpu5090`).
- 코드를 고쳐 push했으면 `git pull` → 빌드 → 실행까지 한 번에 안내한다.
- 사용자 컴퓨터에서 명령을 직접 실행할 수는 없다. 명령을 주고 출력을 받아서 판단한다.

## 1. 전체 그림
팀 파이널 프로젝트 "공장 작업 보조 로봇"에서 사용자는 **모바일 로봇(빅핑키 + OMX 팔)** 담당.
작업자가 "핑키야, ~" 하고 말하면 로봇이 알아듣고 움직이는 것이 음성 부분의 목표.

```
[무선 마이크] → stt_node → /voice/command ("A구역으로 가")
                         → (다음 단계) 명령 해석 노드 → Nav2 이동 / 손 든 사람 찾기
```

## 2. 장비와 실행 위치
| 장비 | 내용 |
|---|---|
| 노트북 (`yeob`) | MSI Bravo 17, RTX 4060 8 GB, Ubuntu 24.04, ROS 2 Jazzy. **빅핑키 상판 뒤쪽에 올려서 씀.** STT와 카메라 인식은 여기서 돌린다 |
| 마이크 | MATA STUDIO Wireless (USB-C 무선 수신기). `arecord -l`에서 card 4, **sounddevice 번호 10**, 입력 1채널, **48 kHz만 지원** (코드에서 16 kHz로 변환). **번호는 USB 를 뺐다 꽂으면 바뀜** (수신기를 뺐더니 10번이 hdmi 가 돼서 stt_node 가 죽었음) → `mic_name`(이름 일부)으로 지정하도록 추가. stt_node 는 마이크가 없거나 빠지면 3초마다 다시 찾음 (2026-11-26) |
| 빅핑키 | `ssh vic1` (vic1.local = 192.168.0.6, 사용자 `vic`). 모터·라이다. **bringup: `ros2 launch vicpinky_bringup bringup.launch.xml`** |
| 5090 서버 | `ssh gpu5090` (100.125.82.4, Tailscale, 사용자 `team_b`). LLM·학습용 예정. LLM 설치 여부는 아직 확인 안 함 |

ROS_DOMAIN_ID는 52 (노트북·빅핑키 같아야 함. 아직 양쪽 확인 안 함).

## 3. 저장소
- GitHub: `JunYeoby/gongubot_mobile_robot` (Private). (2026-12-02 `vicpinky_voice` 에서 이름 바꿈)
- 노트북 위치: `~/vicpinky_ws/src/vicpinky_voice` (vic_pinky 원본 `~/vicpinky_ws/src/vic_pinky`와 나란히, 원본은 수정하지 않음)

```
vicpinky_voice/            ← 저장소 루트 (패키지 여러 개)
├── mobile_robot_voice/        음성 (이 문서)
├── mobile_robot_perception/   손 든 사람 인식 (YOLO-pose)
├── mobile_robot_approach/       손 든 사람에게 다가가기 (카메라 방향 + 라이다 거리)
├── mobile_robot_arm/          OMX 받침 트레이 "받쳐줘"/"됐어" (웨이포인트 재생)
├── mobile_robot_interfaces/   메시지 (PersonTarget)
└── mobile_robot_bringup/  노트북 쪽 전부 한 번에 켜는 launch (robot.launch.xml)
                           ※ 이름 주의: vic_pinky 원본에 `vicpinky_bringup`(빅핑키 자체 bringup)이 이미 있어서 겹치지 않게 이 이름으로 함
```

## 4. 파이썬 환경 (중요, 여기서 시간을 많이 썼음)
- 전용 venv: **`~/venvs/mobile_robot`** (`python3 -m venv --system-site-packages`)
  - `--system-site-packages`: rclpy와 시스템 numpy 1.26을 쓰기 위해 필요
  - 주의: 이 옵션이면 **`~/.local`의 패키지도 venv에 보인다.** 그래서 `pip install --user`는 절대 쓰지 않는다. 처음에 `--user`로 깔았다가 venv에 아무것도 안 들어가는 문제가 있었고, `~/.local`에서 전부 지웠다
- 설치: `pip install -r mobile_robot_voice/requirements.txt -r mobile_robot_voice/requirements-gpu.txt`
  - `numpy<2` 고정 (ROS 2 Jazzy가 numpy 1.x 기준)
  - `brotli>=1.2`, `zstandard`: 우분투 기본 brotli 1.1.0이 새 huggingface_hub(httpx2)와 안 맞아 모델 다운로드 중 `TypeError: process() takes no keyword arguments`가 났음
  - GPU: `nvidia-cublas-cu12`, `nvidia-cudnn-cu12==9.*`. `LD_LIBRARY_PATH` 설정 대신 `stt_core._preload_cuda_libs()`가 ctypes로 미리 불러온다
- 빌드: venv를 켠 상태에서 **`python -m colcon build`** (그래야 실행 파일 shebang이 venv 파이썬이 됨. 그러면 `ros2 run` 때는 venv를 안 켜도 됨)
```bash
# [노트북]
source /opt/ros/jazzy/setup.bash
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws
python -m colcon build --packages-select mobile_robot_voice
source install/setup.bash
```

### 한 번에 실행 (2026-11-26 추가, 실제 실행 확인 전)
```bash
# [노트북]
ros2 launch mobile_robot_bringup robot.launch.xml                               # 팔 + 음성
ros2 launch mobile_robot_bringup robot.launch.xml follow:=true dry_run:=false  # + 이리 와 (로봇 위)
```
arm_server 는 launch 안에서 `~/venv/il/bin/python -I`로 실행 (`-I`: ROS 의 PYTHONPATH(3.12)가 3.10 venv 에 섞이지 않게)
- 주의 (겪은 일): ROS 2 launch 에서 include 에 넘긴 인자는 밖으로 새어 나간다. STT `model:=large-v3-turbo` 가 손 인식 launch 의 `model`(YOLO)을 덮어써서 raised_hand_node 가 죽었음 → include 를 `<group>`으로 감싸고 YOLO 모델을 직접 넘김
- 팔·음성은 `robot` 한 줄로 실제 확인함 (마이크 이름 MATA 자동 연결, 받쳐줘/됐어 2회). "이리 와"는 위 문제로 아직 확인 전
- 호출어 오인식 "인기야" 추가
- **2026-11-27 전체 실제 확인 완료**: 빅핑키 bringup + `robot follow:=true dry_run:=false camera_x:=0.25` 로 이리 와(다가가서 정지) → 받쳐줘 → 받친 채 이리 와(거절, "작업 중") → 됐어 반복, 사용자: "다 너무 잘 된다"
- **팔로워 전원: 보조배터리 + USB-C PD 12V 트리거 케이블(5.5×2.5)** 로 바꿔서 무선으로 동작 확인 (어댑터 DVE DSA-60PFJ-12 12V 5A 대신). 반복 동작 중 전원 끊김 없음

## 5. 코드 구조
| 파일 | 내용 |
|---|---|
| `stt_core.py` | ROS 없는 핵심. `Recorder`(마이크 녹음, 소리 크기로 문장 시작·끝 판단), `Transcriber`(faster-whisper), `split_wake`/`WakeGate`(호출어), `main()` = `stt_test` 단독 테스트 |
| `stt_node.py` | ROS 2 노드. 녹음·변환은 별도 스레드, 결과를 토픽으로 |
| `launch/stt.launch.xml` | 노드 실행. 기본 GPU + large-v3-turbo |
| `command_rules.py`, `command_node.py` | `/voice/command` 해석 (규칙): 받쳐줘·됐어·이리 와·멈춰·○○로 가 → 각 서비스 호출 + `/robot/say`로 대답 (2026-11-26) |
| `launch/voice.launch.xml` | stt + tts + command 한 번에 |
| `tts_node.py`, `launch/tts.launch.xml` | `/robot/say` → 스피커. edge-tts(캐시 `~/.cache/vicpinky_tts`), 실패 시 espeak-ng (2026-11-26 추가, 실제 소리 확인 전) |

동작 세부
- 녹음: 시작 1초 동안 주변 소음 측정 → 그 3배(`start_ratio`)보다 크면 녹음 시작, 0.8초 조용하면 끝, 최대 8초. 시작 전 0.3초도 같이 붙임
- 마이크가 16 kHz를 못 열면 기본 샘플레이트(48 kHz)로 열고 `np.interp`로 16 kHz 변환
- Whisper: `language='ko'`, `beam_size=1`, `vad_filter=True`, `initial_prompt=DEFAULT_PROMPT`
- `DEFAULT_PROMPT = '핑키야, 이리 와. A구역으로 가. B구역으로 가. 대기 위치로 가. 충전하러 가. 멈춰. 받쳐줘. 됐어.'` — 인식 힌트
- 조용할 때 지어내는 문장("시청해주셔서 감사합니다" 등)은 버림 (`HALLUCINATIONS`)
- 호출어 `WAKE_WORDS = 핑키야, 핑키, 핑끼야, 핑기야, 핑키아, 빙키야, 핑크야` (Whisper 오인식 포함)
  - "핑키야, A구역으로 가" → `A구역으로 가`
  - "핑키야" 후 5초(`wake_window`) 안에 "A구역으로 가" → `A구역으로 가`
  - 호출어 없는 말 → 무시

토픽
| 토픽 | 타입 | 내용 |
|---|---|---|
| `/voice/text` | std_msgs/String | 들린 문장 전부 (디버깅) |
| `/voice/command` | std_msgs/String | 호출어를 들은 명령만, 호출어는 뗀 문장 |

## 6. 테스트 결과
| 조건 | 결과 |
|---|---|
| CPU + small | 변환 1.3~1.6초. "A구역으로 가", "B구역으로 가", "멈춰" 정확 |
| 위와 같음, 힌트에 없는 문장 | 엉망. "공구 보관함 앞으로 가 줘" → "공공공원 한 마뿔음으로 가죠" |
| **GPU(4060) + large-v3-turbo** | **사용자 확인: 잘 됨.** 이걸 기본으로 씀 |
| 호출어 | 코드 구현·단위 테스트 완료. 실제 마이크로 `--wake` 테스트 결과는 아직 못 받음 |

실행 예
```bash
# [노트북]
ros2 run mobile_robot_voice stt_test --mic 10 --device cuda --model large-v3-turbo --wake
ros2 launch mobile_robot_voice stt.launch.xml mic_device:=10
ros2 topic echo /voice/command
```

## 7. 결정 사항
- **STT는 노트북 GPU에서** (마이크가 노트북에 꽂힘, 지연 최소). 무거운 LLM·학습은 5090 서버
- **Silero VAD로 바꾸지 않음** (사용자 결정. 지금의 소리 크기 기준으로 충분)
- **호출어 사용** (사용자 결정)
- LLM은 5090 서버에서 돌리고, **서버 응답이 없으면 규칙 기반 해석으로 대체**할 계획
- 첫 단계 LLM은 **이동 명령만** 해석 (`{"action": "go", "target": "A구역"}`). 공구 명령(가져와줘·반납)은 OMX 모방학습 뒤로 미룸
- **받쳐줘는 모방학습 대신 웨이포인트 재생**으로 먼저 구현 (2026-11-25, `mobile_robot_arm`). 사용자가 리더 팔로 경로 `cycle`(11점)을 찍음: **1~6번 = 받쳐줘**(home → 거치대에서 떼기 → 내밀기), **7번~ = 됐어**(거치대에 돌려놓기 → home). 재생은 잘 된다고 확인함

## 8. 다음 할 일
> 전체 로드맵·모듈별 평가는 사용자에게 보낸 `mobile_robot_dev_briefing.md` 참고 (4층 구조: 대화층 / 임무층 / 기능층 / 장치층)

**2026-11-27 오후 추가 (실제 로봇 확인 전, 가짜 로봇·순수 로직 테스트만)**
- (2026-12-02 부터 표준 twist_mux + wheel_guard 로 바뀜, `mobile_robot_safety/README.md`) 예전 `mobile_robot_safety` `cmd_vel_mux`: 입력 `/cmd_vel_teleop`(100) `/cmd_vel_mission`(80) `/cmd_vel_follow`(50) `/cmd_vel_nav`(10) → `/cmd_vel`. `/robot/stop_lock`(멈춰, latched) 이면 전부 막음, `/arm/state` 작업 중이면 follow·nav 막음. approach_node 는 robot.launch 에서 `cmd_topic:=/cmd_vel_follow`. Nav2 붙일 때 `/cmd_vel_nav`로 remap
- `mobile_robot_mission` `mission_node` + `fetch_mission.py`: "○○ 가져와줘" 상태 머신 CHECK → PICK → [TURN] → [GIVE] → WAIT_TAKE("됐어") → RELEASE → DONE, 30초 지나면 PUT_BACK(give·pick 거꾸로), 멈춰 → STOPPED → 됐어 → PUT_BACK. 상태도는 `mobile_robot_mission/README.md`
- arm_server 에 `run` 명령 (이름 있는 경로, reverse, after=holding/idle). 새 상태 `moving_run`, `holding`. 가져와줘 하다 멈춘 팔에는 받쳐줘/됐어 거절
- command_rules: `fetch` (드라이버→driver, 스패너/렌치→wrench). command_node: fetch → `/mission/request`, 임무 대기 중 "됐어" → confirm, 멈춰 → stop_lock + 임무 cancel
- **사용자가 할 일**: `tray_teach.py teach pick_driver / give / release / pick_wrench` 로 경로 배우기 (방법은 mobile_robot_mission/README.md), 그다음 `robot` 으로 "핑키야, 드라이버 가져와줘"
- 모방학습은 나중에 `pick_<tool>` 자리를 정책 실행으로 바꾸는 방식 (상태 머신 그대로)
- **사고 (2026-11-27)**: grip_probe `--pose give_test` 실행 중 팔이 크게 돌아 전선이 감길 뻔함. 원인: 건넴 자세의 shoulder_pan 이 ±100(=±180°) 경계 근처라, 힘이 빠진(off) 사이 경계를 넘어가 값이 부호가 뒤집혔고, 거기서 원래 자세로 보내자 모터가 반대로 거의 한 바퀴 돎.
  → `tray_teach.wrap_risk` 로 **모든 팔 이동(tray_teach·grip_probe·arm_server) 전에 검사**: 지금·목표 부호가 반대이고 둘 다 70 넘음, 또는 한 번에 120 넘게 돎 → 이동 거부. 저장할 때 85 넘는 관절은 경고.
  **근본 해결은 남음**: 받쳐줘 hold(pan 99)·건넴 자세가 원래 경계 근처. 자세를 안쪽(±85 이내)으로 다시 잡거나, shoulder_pan 캘리브레이션을 90° 옮기기(모방학습 녹화 전에)
- **잡았나·당겼나** (grip_probe 측정 → 반영): 빈손 47.5 / 드라이버 50.5 → 꽉 쥐기(c) 뒤 실측 드라이버 48.8~50.5라 `grasp_min` 48.2. 당김은 '목표와의 차이'로 보면 당길 때 처짐이 펴져 오히려 작아짐(실측 −1.3~−3.8) → 내민 직후 자세 대비 관절 움직임으로 판단, `pull_delta` 0.8. 그리퍼·손목 전류는 항상 같아서 안 씀. arm_server `sense`, mission 의 PICK 뒤 확인(빈손이면 한 번 재시도), WAIT_TAKE 에서 당기면 놓기. 노트북 카메라로 건넴 자세에서 그리퍼와 손이 같이 보이는 것 확인함(hand_view.jpg)
- **다가가기 부드럽게** (`mobile_robot_approach/smooth.py`): 사용자 피드백 "이리 와 할 때 뚝뚝 끊겨서 옴, 좌우로 살짝 움직이면 부드러움이 없음" → 필터·데드밴드·연속 감속·잠깐 놓침 유지·히스테리시스·가속도 제한, 20 Hz. 시뮬레이션에서 멈췄다 가기 38회 → 0회. 실제 로봇 확인 전 (파라미터는 mobile_robot_approach/README.md)

0. ~~받쳐줘/됐어 실제 확인~~ → **완료 (2026-11-26, 사용자: 성공률 매우 높음).** 안전장치(팔 작업 중 주행 금지)도 실제로 확인함:
   따라오기 켠 상태에서 /arm/support → "팔 작업을 시작해서 멈출게요." 후 OFF, 다시 /follow/enable → success=False + "작업 중이에요…"
1. **맵 만들기 (진행 중)**: 테스트용 맵을 키보드 조종으로 그리는 중 (`map_building.launch.xml` on 빅핑키, RViz·teleop on 노트북, 저장 `~/maps/test_map`). 웹 SLAM은 목표를 찍어도 로봇이 안 움직여서 보류. 실제 공간 배치가 정해지면 다시 그림. 파라미터는 vic_pinky 기본값 유지 (사용자 결정)
2. **장소 등록**: 로봇을 세워 두고 현재 위치(`/amcl_pose` 등)를 이름("A구역")으로 저장하는 도구. 저장된 장소 이름을 **Whisper `prompt`에 자동으로 넣기** (힌트에 없는 단어 인식이 약했던 문제 해결용)
3. **명령 해석 노드**: 규칙 기반 `command_node` 만듦 (2026-11-26). `/voice/command`에 글자로 보내는 시험은 실제로 확인함 (TTS 소리, 팔 연결 전 거절 → USB 꽂으면 자동 연결 → 받쳐줘·이미 받치는 중·A구역(지도 없음)·됐어). **마이크로도 확인함**: "핑키야, 받쳐줘" ×2 (두 번째는 "이미 받치고 있어요"), "핑키야, 됐어" ×2 (두 번째는 "받치고 있는 트레이가 없어요") 모두 정상. 남은 것: "○○로 가" → 등록된 장소인지 확인 → Nav2 `NavigateToPose` (지금은 "지도가 없어요"만 말함). 나중에 5090 LLM으로 해석 교체 (출력 형식 같게)
4. ~~"핑키야, 이리 와" 연결~~ → command_node 가 `/person/select` → `/follow/enable true` 부름. 실제 확인 필요
5. 5090 서버에 LLM(Ollama 등)이 있는지 확인 (`ssh gpu5090`, 사용자 말로는 다른 팀원이 venv를 만들어 뒀다고 함)

## 9. 참고: 다른 패키지 상태 (요약)
- `mobile_robot_arm`: 자세한 건 `mobile_robot_arm/README.md`
  - LeRobot venv(`~/venv/il`, Python 3.10)와 ROS(Python 3.12)가 달라서 **`arm_server.py`(LeRobot, 팔로워 연결 유지) + `arm_bridge`(ROS 노드)를 소켓(127.0.0.1:5577)으로** 연결
  - LeRobot 팔 명령은 `lerobot-teleoperate`와 같은 `--robot.type=omx_follower --robot.port=/dev/omx_follower --robot.id=omx_follower_arm`. 값 단위 팔 -100~100(1 ≈ 1.8°), 그리퍼 0~100
  - 경로 파일 `~/tray_seq.json`, 도구 `tray_teach.py` (teach / play / retake / add / del / slow / nudge / off, `teach --keep N`)
  - Ctrl+C·재생 종료 = 팔 힘 OFF (사용자 요청). 단 arm_server 는 받쳐줘 뒤 힘을 유지하고, 됐어로 home 에 온 뒤에만 힘을 뺀다
  - arm_server 는 팔(USB·12V)을 나중에 꽂거나 중간에 뺐다 꽂아도 2초마다 다시 연결 (`offline` 상태). 사용자가 서버를 먼저 켜고 팔을 꽂아서 안 움직였던 문제 대응 (2026-11-26)
  - 음성은 `command_node`가 해석해서 `/arm/support`·`/arm/done`·`/arm/stop` 서비스로 부름. arm_bridge 의 `listen_voice`는 기본 false (둘 다 켜면 명령이 두 번 들어감)
  - **실제 로봇으로 확인 완료, 받쳐줘 모듈은 끝** (2026-11-26)
  - 받쳐줘의 역할 정의 (사용자): 작업자 옆에 서서 공구를 받아 주는 **보조(서브)** 역할. 트레이를 든 채 이동하는 경우는 없음
    (따라다니기·다른 구역 이동 없음. 이동할 땐 "됐어"로 돌려놓고, 공구는 핑키 위 공구함에 둠)
  - 그래서 안전장치만 넣음: 팔이 작업 중이면 approach_node가 안 움직이고, "이리 와"(=/follow/enable) 요청이 오면 거절 + `/robot/say`로 "작업 중" 알림.
    arm_bridge도 음성 명령을 거절할 때 `/robot/say`로 이유를 알림. `/robot/say`는 `mobile_robot_voice` `tts_node`가 스피커로 읽음
  - 결정: 팔 모터 장시간 유지 온도 문제는 시연에서 무시 (사용자 결정). 거치대는 상판 자석만으로는 밀려서 테이프로 고정
  - 겪은 일: 13번 모터(elbow) "Missing motor IDs" → 과부하 보호로 꺼진 것으로 보고 12V 전원 재투입 안내. 받침 트레이는 한 번에 뽑으면 브릿지가 실처럼 처져서 본체+아래 프레임 2조각으로 나눠 순간접착제로 붙임
- `mobile_robot_perception`: YOLO11n-pose + ByteTrack. 점수 = (어깨 높이 − 손목 높이) / 어깨 너비, 0.3 초과가 1초 중 70% 이상이면 확정. `/person/target`(PersonTarget) 발행, `/person/select`·`/person/reset` 서비스. 책상 테스트 완료
- `mobile_robot_approach` `approach_node`: 카메라 방향 ±6° 안의 가장 가까운 라이다 점 덩어리 = 사람. 0.15 m/s, 1.0 m부터 감속, 0.5 m 정지, 회전 0.4 rad/s. 기본 꺼짐 + dry_run. 노트북 카메라 위치 `camera_x=-0.25`. **실제 로봇으로 따라오기 확인함.**
  - 남은 확인: `Ctrl+C` 때 정지 명령이 안 가던 문제를 고침(SignalHandlerOptions.NO) — 재확인 필요. 노드를 꺼도 로봇이 조금씩 움직였는데, 빅핑키 bringup에 0.5초 cmd_vel 타임아웃이 있으므로 **다른 노드가 `/cmd_vel`을 보내고 있었을 가능성** (`ros2 topic info /cmd_vel -v`로 확인 필요, ROS_DOMAIN_ID 충돌 의심)
- 빅핑키 사실: `/cmd_vel`, `/scan_filtered`, 라이다는 base_link 기준 x=0.185에 **yaw 180°로 뒤집혀** 장착(TF로 처리), 최고 0.25 m/s, 가속 제한 0.4 m/s²

## 다음: 가져와줘 모방학습
- 계획: `docs/IL_PLAN.md`. 핵심: 그리퍼는 열기/꽉 쥐기 두 값으로 다루고(`teleop_action_processor` 에서 바꿔 녹화), 정책은 `pick_<tool>` 구간만. 나머지는 임무 노드 그대로.
- 그리퍼 보호: 움직일 땐 최대 전류, 쥔 채 멈춰 기다릴 땐 350 mA(`GRIP_HOLD_MA`, Goal_Current). WAIT_TAKE 에서 1초마다 온도 로그, 60°C면 되돌려 넣기(`hot`), 당기지 않았는데 grasp_min 아래로 닫히면 빠짐(`slip`) → 열고 home. 실측: 최대로 30초 쥐면 26→33°C.

## 남은 위험: shoulder_pan 이 ±100(±180°) 경계 옆
- 받쳐줘 자세 pan 99.46(cycle 6번), 건넴 자세 97.7(give). 힘이 들어가 있으면 그 값을 유지해서 저절로는 안 넘는다.
- 넘는 경우: 그 자세에서 바깥 힘으로 밀 때. 공구를 당기면 관절이 1.3~3.8 단위 움직였다(2026-11-27). 넘어가면 경계 보호(`wrap_risk`)가 한 바퀴 도는 건 막지만, 팔이 멈추고 손으로 돌려 놓아야 한다.
- 근본 해결(손 위치 따라 건네기 전에 필요): pan 기준을 90°(50 단위) 옮긴다. 팔로워·리더 캘리브레이션을 같이 바꾸고, tray_seq.json 의 pan 값도 −50 변환한다. 그러면 home −49.5, 건넴 47.7, 받쳐줘 49.5 로 모두 범위 가운데에 온다.

## 손 따라 건네기 (hand_give) — 높이 맞추기 실기 확인 (2026-11-27), 바퀴 회전은 아직
- 설계: 좌우는 바퀴 회전, 높이는 give_grid 3자세 섞기, 기다리는 중 한 번만 보정, 놓을 때 스르르 열기. 상세는 mobile_robot_mission/README.md.
- 에이전트 3명 교차 검증 결과도 같은 방향 (풀 IK·연속 추종은 비추천, 팔 뻗은 채 바퀴 금지).
- 새 것: /person/wrists(JSON), handover.py(계산), give_calib(보정), arm_server run 의 qs/grip/start, tray_teach.open_ramp.
- 실기 결과: 보정 v 470/421/346 (u 304~336). 손 v=437 → 1·2번 사이, v=357 → 3번 근처로 각각 다른 높이로 내밂. 당김 감지 1.56~1.81 로 매번 놓음. 노트북 위치를 옮기면 give_calib 다시.
- 다음: 빅핑키 브링업 켜고 몸 돌리기 확인 (방향이 반대면 hand_turn_sign:=-1).
- 2026-11-30: 따라가기 추가 (에이전트 3명 교차 검증: "다가오는 동안 따라가고 가까워지면 고정"). arm_server `track_start / track / track_stop` (속도·가속 제한, 끊기면 감속 정지, 충돌 감지), 임무 TRACK 단계. 실기 미검증. 할 일: Dynamixel Profile Velocity/Acceleration 으로 모터 쪽 이중 제한, 섞은 자세 훑어보기 검증.

## 음성 "제자리로 가" (home)
- 말: "핑키야, 제자리로 가" / "홈으로 가" / "원래 자리로 돌아가". 멈춰·됐어가 같이 들리면 그쪽이 먼저.
- command_node → /mission/request {"cmd":"home"} → 임무 노드: 가져와줘 중이면 멈추고 공구를 제자리에 넣음 / STOPPED 면 정리 / 아니면 arm_server `home`.
- arm_server `home`: 지금 자세와 가장 가까운 '찍어 둔 길'의 점부터 그 길 끝(home)까지 (release, cycle 됐어 구간, pick_* 거꾸로). 받쳐줘 중이면 됐어 길. 공구를 꽉 쥐고 있으면 거절, 가장 가까운 점이 25 단위보다 멀면 거절(직선으로 가면 부딪힐 수 있음).
- 2026-11-30: 높이(y)만, joint2 매핑으로 변경 (사용자 결정). give_calib 가 give 자세에서 shoulder_lift±d, wrist_flex∓d 자세를 만들어 보정 (찍은 세 자세에서 lift+elbow+wrist 합이 ≈일정했던 걸 근거로 손목 반대 보정). 좌우(pan)는 고정.

## 안전 장치 정리 (2026-11-30)
- 층별: 모터(Profile_Velocity 상한 30 rpm, 팔 관절) → arm_server(경로 이동 중 추종 오차 > 12 가 0.3초면 멈춤, 따라가기 속도 8·가속 20 제한, 목표 0.5초 끊기면 감속 정지, |관절| ≤ 98.5, 1.2 이내 초과는 잘라 씀, 한 바퀴 위험 거부) → 임무(손 필터·데드밴드, 놓치면 목표 안 보냄, 손이 멈추면 고정 후 당김 감지, 실패 시 고정 자세·제자리 넣기).
- 보정 검사: give_calib 가 손목 보정 방향을 사람에게 확인, v 순서 뒤집힘·높이 차 < 40px·화면 끝 걸침이면 저장 안 하고 give_grid 를 원래대로.
- 단위 테스트: `python3 -m pytest -q tests` (ROS·LeRobot 없이 37개: 계산, 상태 머신, 팔 안전 규칙, 따라가기, 제자리로, 명령 해석, 보정 검사).
- 2026-11-30: 보정을 사람 손바닥 → **자가 보정(마커 없음)**으로. 자세마다 집게 열기/닫기 사진 차이로 집게 화면 위치를 잼 (사람 손 보정은 같은 자세가 실행마다 ~30px 달랐음: 416 vs 387). joint2 는 이 건넴 자세에서 주로 앞뒤로 움직여 높이 매핑 불가 → elbow_flex 사용. 에이전트 교차 검증(사용자가 ArUco 거부 후 2명): 자가 보정 테이블 방식 추천, 노트북 각도 바뀌면 재실행.
- 2026-11-30 (최종 방향, 사용자 결정): **손 y ↔ 팔 높이 직선 매핑**. `give_setup` 하나로 ① 경계 자세 정리(97.5 초과 → 97.0, 백업) ② 팔꿈치 위·아래 범위 찾기(Enter/닿음/한계) ③ 손 y 범위·u_ref 측정. 그리퍼를 카메라로 볼 필요 없음. x 는 빅핑키 회전. 따라가기·안전은 기존 그대로.

## 개발 기록 (포트폴리오용)
- `docs/ENGINEERING_LOG.md`: 결정마다 문제 → 선택지 → 판단 근거 → 결과(측정값), 실수와 교훈. 새 결정이 생기면 여기에 이어 적을 것.

## 2026-12-01 정리 + 새 보정 + 녹화
- 지움: give_calib.py, gripper_locate.py, grip_probe.py, arm_bridge.launch.xml, correct_once, turn_deg, hand_sh_min, hand_track, 손바닥 추정.
- 새 give_setup: w 꾹/x 꾹/Enter (팔 서버 `jog`, 데드맨 0.5초). 기록 ~/handover_logs/setup-*/setup.log.
- 손 고정: 처음 고른 손(왼/오른)만 끝까지 (`offered_hand(side=)`).
- 녹화: handover_recorder (robot hand_give:=true 면 같이), ~/handover_logs/<시각>-<이름>/video.mp4·frames.csv. 다음 할 일: 녹화 파일로 튐 원인 분석.
