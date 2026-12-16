# mobile_robot_arm — OMX 받침 트레이 ("받쳐줘" / "됐어")

OMX 팔로워로 받침 트레이를 거치대에서 떼어 작업자에게 내밀고(받쳐줘), 다시 거치대에 돌려놓는다(됐어).
동작은 리더 팔로 찍은 웨이포인트를 그대로 재생한다 (IK·모방학습 없음).

```
"핑키야, 받쳐줘" → stt_node → /voice/command → command_node → /arm/support → arm_bridge ─(소켓 127.0.0.1:5577)→ arm_server → OMX
```

## 지금 (12-14, C++ 전환 ④)
- 기본 팔 노드 = **C++ `arm_node`** (`src/arm_node.cpp`): 이름·토픽·서비스·액션·파라미터가 파이썬과 같음 → launch 그대로.
  판단(경로·계획·범위·경계·명령 받기·연결 상태)은 ROS 없는 `arm_core` (`src/arm_core.cpp`) →
  파이썬 `arm_core.py`·`arm_node.py` 를 정답으로 gtest 비교 (`tests/arm_golden.py` → `test/arm_golden.json` → `test/test_arm_core.cpp`).
- 되돌리기: `robot arm_node:=arm_node_py` (예전 파이썬 그대로). 파이썬 모듈(il_core·arm_client·arm_ros 등)은 다른 노드가 쓰므로 계속 설치.
- 패키지는 ament_cmake (C++ + `ament_python_install_package`). 파이썬 도구 `arm_bridge`·`arm_torque`·`arm_move` 는 `scripts/` 의 작은 실행 파일로 설치.

## (예전) 왜 프로세스가 둘인가
- LeRobot venv(`~/venv/il`)는 **Python 3.10**, ROS 2 Jazzy(rclpy)는 **Python 3.12** → 한 프로세스에 못 넣는다
- `arm_server.py`: LeRobot venv에서 실행. 팔로워 연결을 **계속 유지**한다
  (LeRobot은 연결할 때마다 팔 힘을 잠깐 빼서, 트레이를 든 채 다시 연결하면 위험)
- `arm_bridge`: ROS 노드. 음성 명령을 받아 소켓으로 전달, 상태를 `/arm/state`로 발행

## 파일
| 파일 | 실행 환경 | 내용 |
|---|---|---|
| `scripts/tray_teach.py` | `~/venv/il` | 웨이포인트 저장·수정·재생 도구. 저장 파일 `~/tray_seq.json` |
| `scripts/arm_server.py` | `~/venv/il` | 팔 동작 서버. 경로 하나를 `--support-end` 번호에서 둘로 나눔 |
| `scripts/motor_info.py` | `~/venv/il` | 모터 설정 **읽기만** (Homing_Offset·위치 한계·동작 모드·지금 위치·이음매까지 각도). robot 꺼진 상태에서. 결과 `~/robot_logs/motor_info-*.json` |
| `mobile_robot_arm/arm_bridge.py` | ROS (`~/venvs/mobile_robot`) | `/arm/support`·`/arm/done`·`/arm/stop` 서비스, `/arm/state`, 거절 이유 `/robot/say`. `listen_voice:=true`면 `/voice/command`를 직접 들음(기본 끔, command_node와 같이 켜면 두 번 들어감) |
| `mobile_robot_arm/arm_client.py` | 둘 다 | 소켓 클라이언트, 음성 문장 → 명령 규칙 |

## 상태
`idle`(home, 힘 OFF) → `moving_support` → `supporting`(트레이 내민 채 힘 유지) → `moving_done` → `idle`
- "멈춰" → `stopped` (그 자리에서 힘 유지). `stopped`/`error`에서는 받쳐줘(처음부터)·됐어(돌려놓기) 둘 다 받음
- 움직이는 중에 온 받쳐줘·됐어는 거절
- `arm_server`를 Ctrl+C로 끄면 팔 힘 OFF (트레이를 들고 있으면 손으로 받칠 것)
- **`offline`: 팔이 연결 안 됨.** 2초마다 다시 연결을 시도하므로 서버를 먼저 켜고 USB·12V를 나중에 꽂아도 된다.
  중간에 빠졌다 다시 꽂으면, 쉬던 중이었으면 `idle`, 움직이거나 받치던 중이었으면 `stopped`로 돌아온다

## 1. 웨이포인트 저장 (한 번만)
```bash
# [노트북] LeRobot venv. lerobot-teleoperate·arm_server 는 꺼 둘 것 (같은 포트)
source ~/venv/il/bin/activate
cd ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/scripts
python tray_teach.py teach cycle        # 1~6번 = 받쳐줘(home → 떼기 → 내밀기), 7번~ = 됐어(돌려놓기 → home)
python tray_teach.py play cycle --step --speed 1.5
python tray_teach.py retake cycle 8     # 마음에 안 드는 점만 다시 (add / del / slow / nudge 도 있음)
```
받쳐줘 마지막 점 번호가 6이 아니면 `arm_server.py --support-end N`으로 맞춘다.

## 2. 실행
```bash
# [노트북] 한 번에 (팔 서버 + 브리지 + 음성 + 임무 + 바퀴 교통정리)
robot                      # = ros2 launch mobile_robot_bringup robot.launch.xml
robot hand_give:=true      # + 카메라·손 인식·건네기 녹화

# 팔만 따로: ros2 launch mobile_robot_arm arm.launch.xml
```
음성 없이 시험: `ros2 service call /arm/support std_srvs/srv/Trigger`, `/arm/done`, `/arm/stop`

## 음성 규칙 (`arm_client.to_arm_cmd`)
띄어쓰기·문장부호를 지우고 포함 여부로 판단. "멈춰"가 같이 있으면 멈춰 우선.
- 받쳐줘: 받쳐줘, 받쳐, 바쳐줘, 받혀줘 …
- 됐어: 됐어, 됬어, 됐다, 다했어, 끝났어 …
- 멈춰: 멈춰, 스톱, 정지
