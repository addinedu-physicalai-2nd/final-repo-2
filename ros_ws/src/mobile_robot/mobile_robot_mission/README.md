# mobile_robot_mission — 임무층 ("가져와줘")

## 지금 (12-14, C++ 전환 ⑤)
- 기본 임무 노드 = **C++ `mission_node`** (`src/mission_node.cpp`): 이름·토픽·액션·파라미터가 파이썬과 같음 → launch·mobile_robot.yaml 그대로.
  판단은 ROS 없는 `mission_core`: `fetch_mission` (가져와줘·넣어줘·정리 상태 머신), `handover` (손 고르기·높이), `mission_logic` (당김·요청·steer·Stall), `json`.
- 같은지 확인: `tests/mission_golden.py` 가 파이썬 임무를 가짜 io 로 돌려 **부른 순서·인자·받은 답**을 모두 기록 → `test/mission_golden.json`
  → `test/test_mission_core.cpp` 가 C++ 임무에 그 기록을 되돌려 주며 한 호출씩 비교 (말·사건·로그·팔 명령·임무 기록까지).
- 되돌리기: `robot mission_node:=mission_node_py` (예전 파이썬 그대로). 패키지는 ament_cmake (C++ + `ament_python_install_package`).


여러 단계로 이루어진 작업의 **순서와 실패 대처**를 맡는다. 각 기능(팔·바퀴)은 순서를 모르고, 이 노드가 지휘한다.

```
"핑키야, 드라이버 가져와줘" → stt → command_node ─/mission/request {"cmd":"fetch","tool":"driver"}─▶ mission_node
                                                                                                   ├─ 팔: arm_server "run" (소켓)
                                                                                                   ├─ 바퀴: /cmd_vel_mission → twist_mux (손 쪽으로 몸 돌릴 때)
                                                                                                   └─ 말: /robot/say → tts
```

## 상태도 (가져와줘, 2026-12-07 단순화)

건넬 자리는 **한 번** 정해서 내밀고, 마지막 10~20 cm 는 사람이 맞춘다 (업계 방식, `docs/ENGINEERING_LOG.md` D22).

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CHECK: "○○ 가져와"
    CHECK --> FAILED: 팔 작업 중 / 연결 안 됨 / 경로 안 배움 / 손 카메라 꺼짐
    CHECK --> PICK: 팔 idle
    PICK --> PICK: 빈손 → 한 번 다시
    PICK --> FAILED: 두 번 다 빈손 / 팔 에러
    PICK --> FIND_HAND: 손 건네기 (보정 있음)
    PICK --> GIVE: 손 건네기 안 씀 → 고정 give
    FIND_HAND --> PUT_BACK: 앞에 사람 없음 (좌우 한 번 둘러봐도) / 0.6 m 보다 가까움
    FIND_HAND --> FIT_DIST: 조금 멂 (0.4 m 안)
    FIND_HAND --> GIVE: 손 높이 (또는 기본 높이)
    FIT_DIST --> GIVE
    GIVE --> WAIT_TAKE: 다 내민 뒤 "여기 있어요"
    WAIT_TAKE --> RELEASE: 당김 / "됐어"
    WAIT_TAKE --> PUT_BACK: 30초 (15초에 "받으세요" 한 번) / 그리퍼 60°C
    RELEASE --> TURN_BACK: 몸을 돌렸으면
    RELEASE --> DONE
    TURN_BACK --> DONE
    PUT_BACK --> DONE
    DONE --> IDLE
    FAILED --> IDLE
    PICK --> STOPPED: "멈춰"
    GIVE --> STOPPED: "멈춰"
    WAIT_TAKE --> STOPPED: "멈춰"
    STOPPED --> PUT_BACK: "됐어" / "제자리로 가"
```

| 상태 | 하는 일 | 로봇이 하는 말 |
|---|---|---|
| CHECK | 팔이 idle 인지, 경로를 배웠는지, 손 카메라가 켜졌는지 | (실패 시) "지금 다른 작업 중이에요" 등 |
| PICK | `pick_<tool>` → **그리퍼 위치로 잡았나 확인** (48.2 미만이면 거꾸로 돌아가 한 번 다시) | "네, ○○ 가져다 드릴게요." |
| FIND_HAND | ① 앞에 사람이 있나 (손 카메라 그 방향 또는 앞 카메라 정면, 1초). 없으면 정면 → 왼 30° → 오른 30° 한 번만 둘러봄, 그래도 없으면 PUT_BACK ② "손을 내밀어 주세요" → **최대 6초 한 번** 내민 손을 봄. 못 보면 기본 높이 ③ 팔 뻗기 직전 라이다로 지금 거리: 0.6 m 보다 가까우면 한 번 부탁, **못 재거나 그래도 가까우면 PUT_BACK** ④ 손(없으면 몸 가운데)이 그리퍼 앞에 오게 몸 한 번 | "○○ 드릴게요. 손을 내밀어 주세요." |
| FIT_DIST | 건넬 거리 D 보다 0.08~0.48 m 멀면 한 번 천천히 다가감(최대 0.4 m 이동). **"뒤로/가까이" 안내는 안 함** | |
| GIVE | 손 높이(또는 보정 가운데 높이) 자세로 **한 번** 내밂 (70% 보통 속도, 30% 천천히) | |
| WAIT_TAKE | **팔은 움직이지 않음.** 당기면(관절 0.6 + 전류 25, 0.25초) 놓음. "됐어"도 됨 | "○○ 여기 있어요. 잡아서 가져가세요." (15초에 "○○ 받으세요.") |
| RELEASE | 그 자리에서 그리퍼만 열고 → release 2번부터 (물러나기 → home) | "필요하면 또 불러 주세요." |
| PUT_BACK | 계산한 자세로 내밀었으면 `pick_<tool>` 거꾸로(온 길 되돌아감) → 몸 되돌리기. 고정 `give` 였으면 `give` 거꾸로 → 몸 → `pick` 거꾸로. **바퀴는 늘 팔을 접은 뒤** | "안 가져가셔서 다시 넣어 둘게요." / "○○는 제자리에 넣을게요." |
| STOPPED | "멈춰"로 멈춘 상태. 팔은 그 자리에서 힘 유지 | "멈췄어요. '됐어'라고 하시면 공구를 제자리에 넣을게요." |

임무 중에는 "받쳐줘"·"이리 와"를 받지 않는다 ("지금 공구 전달 중이에요"). 팔이 공구를 든 상태(`holding`)에서는 twist_mux 잠금(wheel_guard)이 다가가기·Nav2 를 막는다.

## 팔 경로 배우기 (`tray_teach.py`, 이름 고정)

```bash
# [노트북] LeRobot venv. robot / lerobot-teleoperate 는 꺼 둘 것
source ~/venv/il/bin/activate
cd ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/scripts
python tray_teach.py teach pick_driver   # 드라이버 칸에서 집기
python tray_teach.py teach give          # 내밀기 (공구 공통, 선택)
python tray_teach.py teach release       # 놓고 home (공구 공통)
python tray_teach.py teach pick_wrench   # 스패너 칸에서 집기
```

| 경로 | 첫 점 | 중간 | 마지막 점 |
|---|---|---|---|
| `pick_<tool>` | **home** (그리퍼 열림) | 높이 올리기 → 칸 바로 위 → `s` 내려가기(열린 채) → **같은 자리에서 `c` (꽉 쥐기)** → `s` 들어올리기 | **들고 있는 자세** |
| `give` | `pick` 의 마지막 자세 | | 작업자 쪽으로 내민 자세 |
| `release` | **`give` 마지막 자세 그대로 그리퍼만 열고 `o` (열기)** (당긴 순간 바로 놓이게) | 물러나기 | **home** |

- **꽉 쥐기 (`c`)**: 리더 그리퍼 값(=공구에 닿은 위치)을 그대로 보내면 모터가 거의 힘을 안 써서 공구가 빠짐. `c` 로 표시한 점부터 `o` 점 전까지는 그리퍼에 10 을 보내 최대 힘으로 쥔다 (teach 중에도 바로 적용). give 처럼 표시가 없는 경로는 '들고 있으면' 계속 꽉 쥔 채로 돈다
- 표시만 고치기: `python tray_teach.py grip pick_driver 4 close` (open / none)
- 되돌려 넣기는 따로 배우지 않는다: `pick` 을 거꾸로 돌리면 잡은 자리에서 그리퍼가 열려 공구가 칸에 들어간다
- 경로는 실행할 때마다 다시 읽으므로 arm_server 를 다시 켤 필요 없다
- 공구 트레이 위치가 바뀌면 `pick_<tool>` 을 다시 배운다 (`retake` / `nudge` 로 한 점만 고쳐도 됨)
- 나중에 모방학습 정책이 생기면 `pick_<tool>` 자리를 정책 실행으로 바꾸면 된다 (상태 머신은 그대로)

## 시험

```bash
# 경로를 배운 뒤, [노트북]
robot
# 음성: "핑키야, 드라이버 가져와줘" → (내밀면) 공구 잡고 "핑키야, 됐어"
# 글자로: ros2 topic pub --once /voice/command std_msgs/msg/String "{data: '드라이버 가져와줘'}"
ros2 topic echo /mission/state      # 상태 변화 보기
```

파라미터: `take_timeout`(30 s), `grasp_min`(48.2), `pull_delta`(0.6), `cur_delta`(25). 값은 `mobile_robot_bringup/config/mobile_robot.yaml` (고친 뒤 빌드). 빌드 없이 시험: 복사해 고친 뒤 `robot params_file:=$HOME/my.yaml`

## 잡았나 · 당겼나 (2026-11-27 측정)
| 상황 | 그리퍼 위치 | 그리퍼 전류 | 팔 밀림 |
|---|---|---|---|
| 빈손으로 닫음 | **47.5** (자석 마운트 때문에 끝까지 안 닫힘) | 600 mA (최대) | 0.44 |
| 드라이버 쥠 | **50.5** (흔들림 ±0.01) | 600 mA | 0.49 |
| 손만 댐 | 50.5 | 600 mA | 0.78 |
| 당김 (받아 가듯) | 50.5 | 600 mA | **2.1** |
- 잡았나: 그리퍼 위치 ≥ `grasp_min`(48.2, 꽉 쥐기로 드라이버 48.8~50.5). 다른 공구는 두께가 다르니 그 공구로 다시 재서 확인
- 당겼나: 팔 밀림이 내민 직후보다 `pull_delta`(0.6) 이상 **그리고** 관절 모터 전류 변화 `cur_delta`(25) 이상, `pull_hold`(0.25 s) 넘게 (2026-12-01 pull_probe: 당김 시 위치 2.5~6.7·전류 50~130, 가만히 0.05·5 이하). 전류 방향은 높이마다 달라 크기만 씀. 그리퍼 전류는 변화 없음
- 판단은 arm_server 의 `sense` 명령 (그리퍼 위치, 마지막 목표 자세와의 팔 밀림)
- 나중에: 노트북 카메라로 "손이 그리퍼 근처에 있음"까지 같이 보면 잘못 놓는 일이 더 줄어듦
- 노트북 카메라 확인 (2026-11-27): 건넴 자세에서 그리퍼 끝과 사람 손·상반신이 같이 보임 → 마지막 손 보정과 "손이 공구에 닿음" 확인은 노트북 카메라(YOLO 손목)로 가능

## 손 건네기 (`hand_give:=true`, 기본 켜짐 — D94. 고정 높이는 `hand_give:=false`)

아래 카메라(Lenovo)로 받는 사람의 손 높이를 **한 번** 보고 건넨다. IK 는 쓰지 않는다. 팔을 뻗은 채로는 바퀴를 움직이지 않는다.

- 손 높이(v) → give_grid 자세를 섞음 (`blend_height`). 손을 못 보면 보정 가운데 높이.
- **내민 뒤 다시 맞추지 않는 이유** (12-07 실기 7번): 다시 맞춤이 6번 일어났고 그중 5번은 팔이 선 지 1.5~2.5초 만 = 사람이 **잡으려고 손을 뻗는 동작**. 팔이 31.7초를 더 움직였고, 한 번은 손이 공구에 닿은 채 팔이 움직였을 수 있음(끼임 위험). 업계(도요타 HSR·Fetch·PR2·Hello Robot)도 한 번 정한 자리에서 기다림.
- **"한 걸음 뒤로"를 없앤 이유**: 건넬 거리(1.04 m)에선 원래 아래 카메라에 어깨가 잘린다. 이걸 "너무 가까움"으로 보고 뒤로 부탁 → 다음에 "가까이" (모순, 7번째 시도 69초).
- 팔 서버는 계산한 자세(`qs`)를 **찍어 둔 give_grid·give 자세 범위(±3 단위) 안일 때만** 받는다.
- 팔 서버의 `track`(따라가기) 명령은 남아 있지만 임무는 쓰지 않는다.

준비 (환경이 바뀌면 이것만 다시)
1. `robot`, 공구 없이, 팔은 home → 다른 터미널에서 `ros2 run mobile_robot_calibration give_setup` (팔 노드면 w/x 한 칸씩, 카메라 선이 당기기 전 높이를 위 끝으로)
   - 팔이 건넴 자세로 감 → **w 꾹 = 위로, x 꾹 = 아래로, 떼면 멈춤** (팔 서버 `jog`: 속도·가속 제한, 0.5초 안 오면 스스로 멈춤)
   - 위 끝에서 손바닥을 그리퍼 앞에 대고 Enter (팔 자세 + 손목 y + 가로 위치 + 어깨 폭), 아래 끝에서 Enter (손 안 보이면 화면 아래 끝)
   - 결과: 손목 y 두 점 ↔ 팔 자세 두 개. 기록은 `~/handover_logs/setup-날짜/setup.log`
2. 좌우(x)는 빅핑키가 몸을 돌려 맞춤 (u_ref 기준).
3. `robot hand_give:=true` (바퀴 회전에는 빅핑키 브링업 필요) → "핑키야, 드라이버 가져와줘".

## 녹화 (`handover_recorder`, `robot hand_give:=true` 면 같이 켜짐, 끄려면 `record:=false`)
give_setup 과 가져와줘가 시작·끝을 알리면 `~/handover_logs/<날짜시각>-<이름>/` 에 저장:
- `video.mp4`: 카메라 영상 + 모든 사람의 어깨·팔꿈치·손목 점(신뢰도), 고른 손목(빨강 원), 필터 거친 y(빨강 선), 아래쪽에 수치
- `frames.csv`: 영상 한 장마다 가장 큰 사람의 키포인트, 팔 상태 (임무 debug 칸은 12-07 단순화 뒤로 비어 있음)
