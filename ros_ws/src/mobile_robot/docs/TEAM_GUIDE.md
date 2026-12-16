# 팀 가이드: 이 저장소를 참고해 모듈·메인 시스템 짜기

> 공구봇 팀원용. 순서: **1장(우리 모듈 쓰기) → 2장(새 모듈 틀) → 3장(팀이 정할 것)**.
> 연결할 이름은 [`INTERFACES.md`](INTERFACES.md), 왜 이렇게 했는지는 [`ENGINEERING_LOG.md`](ENGINEERING_LOG.md), 동작 원리는 [`PRINCIPLES.md`](PRINCIPLES.md).

---

## 1. 이동 로봇 모듈을 '블랙박스'로 쓰기

메인 시스템은 안쪽을 몰라도 됩니다. **입구 셋만** 쓰면 됩니다.

| 입구 | 예 |
|---|---|
| 시키기 | `/voice/command` 에 `"드라이버 가져와줘"` (말로 한 것과 똑같이 동작) 또는 `/mission/request` |
| 멈추기 | `/robot/stop_lock` true (TRANSIENT_LOCAL) 또는 `/voice/command` 에 `"멈춰"` |
| 상태 보기 | `/mission/state`, `/follow/state`, `/robot/event` |

```bash
# 메인 시스템 없이 손으로 시험 (로봇이 켜진 상태에서, 빈 터미널)
ros2 topic pub --once /voice/command std_msgs/msg/String "{data: '드라이버 가져와줘'}"
ros2 topic echo /mission/state
```

---

## 2. 새 모듈을 만들 때 쓰는 틀 (이 저장소와 같은 방식)

### 2-1. 어느 층인가부터
`ENGINEERING_LOG.md` 1장 **4층 구조** 그림: 대화 / 임무 / 기술 / 장치. **위층은 아래층을 부르기만 하고, 아래층은 위층을 모르게.**
- 여러 단계 일(집기 → 옮기기 → 건네기) = 임무층, 한 가지 기술(인식, 이동, 팔 동작) = 기술층.

### 2-2. 패키지 모양
```
<모듈>_<역할>/                       예: mobile_robot_mission
├─ package.xml, setup.py, setup.cfg, resource/<패키지>
├─ <패키지>/
│  ├─ <판단>.py        ← ROS 없음. 계산·상태 흐름만 (테스트 대상)    예: fetch_mission.py, mux_core.py
│  └─ <노드>.py        ← 얇은 ROS 껍데기: 토픽 받고 → 판단 부르고 → 보냄   예: mission_node.py, wheel_guard.py
├─ config/*.yaml       ← 조정 숫자 (코드에 박지 않기)
├─ launch/*.xml
└─ README.md           ← 명령 표 + 무엇을 주고받나
```

**왜 판단과 노드를 나누나**: 판단 파일은 ROS·로봇 없이 노트북에서 1초 만에 시험됩니다. 노드에는 "어디서 받고 어디로 보내나"만 남아서 읽기 쉽습니다.

```mermaid
flowchart TB
    subgraph REAL["실제 로봇에서"]
        direction LR
        T["토픽 · 서비스"] --> N["노드 (얇게)<br/>ROS 연결만"] --> O["토픽 · 서비스"]
    end
    subgraph TEST["테스트에서 (로봇 없이)"]
        F["가짜 io<br/>시간·카메라·팔 흉내"]
    end
    C["판단 (ROS 없음)<br/>상태 흐름 · 계산"]
    N <-->|"io 로 연결"| C
    F <-.->|"같은 io 모양"| C
```

### 2-3. 체크리스트

| 항목 | 규칙 | 우리 예 |
|---|---|---|
| 테스트 | `tests/` 에 판단 파일 테스트. 실기 실패는 **녹화 숫자로 재현하는 테스트**를 먼저 쓰고 고침 | `tests/test_fetch_mission.py` |
| 설정 | 숫자는 `config/*.yaml`. 파일 값 타입 = 노드 선언 타입 (30 vs 30.0 다르면 노드가 죽음) | `tests/test_config.py` 가 검사 |
| 이름 | 새 토픽·서비스는 **`INTERFACES.md` 에 추가** (안 하면 테스트 실패) | `tests/test_interfaces_doc.py` |
| 사건 알리기 | 사람이 알아야 할 일은 `/robot/event` `{"icon","text","src"}` 한 줄 | 모든 노드 |
| 숫자 로그 | 1초마다 나오는 숫자는 화면 말고 `~/robot_logs/날짜/<이름>.log` | `mobile_robot_common/diag.py` |
| 자동 검사 | GitHub 에 올리면 CI 가 테스트 + Jazzy 빌드 | `.github/workflows/ci.yml` |

### 2-4. 안전 규칙 (꼭)
- **바퀴**: `/cmd_vel` 에 직접 보내지 말고 `twist_mux.yaml` 에 입력을 한 줄 추가해 자기 토픽으로. 우선순위 **255 금지**(어떤 잠금으로도 못 막음).
- **고장 나면 멈추는 쪽으로**: 신호가 끊기면 "괜찮다"가 아니라 "잠근다". 예: 팔 상태가 1초 끊기면 바퀴 잠금.
- **팔**: home 이 아닌 자세에서 힘을 빼지 않기 (떨어짐). 위치를 모르면 뻗지 않기.
- **잠금처럼 '지금 상태'가 중요한 토픽**은 TRANSIENT_LOCAL (늦게 켜진 노드도 받음, `PRINCIPLES.md` 13장).
- 하드웨어를 움직이는 새 기능은: 테스트 → 저속 실기 → 정상 속도.

---

## 3. 팀이 정해야 할 것 (제안, 합의 필요)

### 3-1. 네임스페이스 (로봇이 여러 대일 때 이름 겹침 막기)
- 문제: 지금 이름이 `/cmd_vel`, `/person/target` 처럼 **전역**이라, 다른 로봇과 한 네트워크면 겹침.
- 제안: 로봇마다 앞에 이름 붙이기 → `/mobile_robot/cmd_vel`, `/arm_robot/cmd_vel` …
  ```xml
  <group>
    <push-ros-namespace namespace="mobile_robot"/>
    <include file="$(find-pkg-share mobile_robot_bringup)/launch/robot.launch.xml"/>
  </group>
  ```
- **우리 쪽 할 일**: 코드에 이름이 `/`로 시작하는 절대 이름으로 박혀 있어서, 이대로는 네임스페이스가 안 붙음 → 상대 이름(`person/target`)으로 바꾸는 작업 필요 (팀이 정하면 진행).
- 같이 정할 것: 다른 팀 로봇과 같은 `ROS_DOMAIN_ID` 를 쓸지(서로 보이게) / 나눌지(아예 안 보이게).

### 3-2. 로봇 상태 공유 `/robot/status` (메인 시스템이 모든 로봇을 한눈에)
제안 형식 (각 로봇이 1초마다, TRANSIENT_LOCAL):
```
string robot        # "mobile_robot"
string state        # IDLE | BUSY | ERROR | OFFLINE
string task         # 지금 하는 일, 예: "fetch driver"
string detail       # 사람용 한 줄, 예: "손을 찾는 중"
float32 battery     # 모르면 -1
geometry_msgs/Pose2D pose   # 지도가 생기면 (map 좌표), 없으면 비움
```
- 우리 모듈은 `/mission/state` + `/follow/state` + `/arm/state` 를 모아 이 하나로 내보내면 됨.

### 3-3. 공용 메시지 패키지
- 팀 전체가 쓰는 메시지(`RobotStatus`, 작업 요청 Action 등)는 **한 패키지**(예: `gongubot_interfaces`)에 두고 모든 모듈이 그걸 씀. 모듈별 메시지는 각자 `<모듈>_interfaces`.

### 3-4. 작업 요청 방식
- 제안: 여러 단계 작업은 **ROS 2 Action** (요청 → 진행 상황 → 결과, 취소 가능). 우리 `가져와줘`도 Action 으로 옮길 예정 (`INTERFACES.md` 5장).

---

## 4. 작업 방식 (이 저장소에서 쓰는 것)

1. **기능 브랜치**에서 작업 → 테스트 통과 → **로봇에서 확인** → main 에 합침 (main = 시연 기준).
2. 큰 설계는 결정하기 전에 **선택지와 이유를 적고**, 독립 검토(사람이든 AI 든 2명) → 같은 결론이면 진행, 갈리면 **데이터(녹화·측정)로** 결정.
3. 결정과 실패는 `ENGINEERING_LOG.md` 에 "문제 → 선택지 → 결정 → 결과"로 남김 (나중에 같은 실수를 안 하게, 발표 자료도 됨).
4. 실기 실패는 녹화(`~/handover_logs`)·숫자 로그(`~/robot_logs`)로 원인을 숫자로 찾고, 그 숫자로 테스트를 만든 뒤 고침.
