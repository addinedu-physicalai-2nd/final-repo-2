# 팔을 ros2_control 로 바꾸는 이유 (팀원용)

> 한 줄: 지금은 **팔만 ROS 밖에서 따로 돈다**(LeRobot + 별도 파이썬 + 소켓). 로보티즈가 OMX 에 권하는 **ros2_control** 로 바꾸면 팔도 다른 모듈처럼 **ROS 표준 방식**으로 다루게 된다.
> 상태: 계획 단계 (`NEXT_SESSION.md` 다음 순서 2·3번). 아직 코드 없음.

---

## 1. 지금 구조와 바꿀 구조

**지금**
```mermaid
flowchart LR
    subgraph ROS["ROS 2 (파이썬 3.12, 가상환경 mobile_robot)"]
        MIS["mission_node"]
        BR["arm_bridge"]
    end
    subgraph OUT["ROS 밖 (파이썬 3.10, 가상환경 il)"]
        SRV["arm_server.py<br/>LeRobot 라이브러리"]
    end
    MIS -->|"TCP 소켓 127.0.0.1:5577<br/>JSON 한 줄"| SRV
    BR -->|"소켓"| SRV
    SRV --> DXL(["다이나믹셀 모터"])
    BR -->|"/arm/state (글자)"| T(["다른 노드"])
```

**바꾼 뒤**
```mermaid
flowchart TB
    MIS["mission_node"] -->|"Action: 경로 따라가"| JTC["관절 경로 컨트롤러<br/>joint_trajectory_controller"]
    JTC --> CM["controller_manager (ros2_control)"]
    CM --> HW["dynamixel_hardware_interface<br/>로보티즈 공식 드라이버"]
    HW --> DXL(["다이나믹셀 모터"])
    HW --> JSB["관절 상태 방송<br/>joint_state_broadcaster"]
    JSB -->|"/joint_states"| T(["다른 노드 · RViz · MoveIt"])
    NOTE["모두 ROS 2 안<br/>가상환경 하나"]
    classDef note fill:#f6f6f6,stroke:#999,stroke-dasharray:4 3
    class NOTE note
```

---

## 2. 왜 바꾸나 (좋아지는 것)

| # | 좋아지는 것 | 지금은 | 바꾸면 |
|---|---|---|---|
| 1 | **가상환경 하나** | LeRobot 때문에 파이썬 3.10 환경을 따로 두고 소켓으로 연결 (결정 기록 D1) | 팔 드라이버가 ROS 패키지라 같은 환경에서 돎. 소켓·별도 프로세스 없음 |
| 2 | **표준 인터페이스** | 팔 상태가 우리만 아는 글자(`holding` 등)와 소켓 JSON | `/joint_states`, Action `FollowJointTrajectory` 같은 **모두가 아는 형식** → 팀원·다른 도구가 바로 씀 |
| 3 | **도구를 그냥 씀** | 팔 모습을 보려면 우리가 따로 만들어야 함 | RViz 로 팔 자세 보기, `ros2 control list_controllers` 로 상태 보기, 시뮬레이터(Gazebo)와 같은 설정 |
| 4 | **MoveIt (경로 계획)** | 경로를 손으로 찍어 재생만 함 | 로보티즈가 OMX 용 MoveIt 설정을 제공 → 목표 위치만 주면 경로 계산 (나중에) |
| 5 | **모방학습 연결** | LeRobot 쪽에서 데이터를 따로 모아야 함 | 로보티즈 **Physical AI Tools** 가 ROS 2 + LeRobot 으로 데이터 수집·학습·실행 → 우리 최종 목표와 같은 길 |
| 6 | **팔 모델 공유** | 팔이 로봇 어디 달렸는지 코드에 숫자로 | URDF(로봇 모양 파일)로 팔·카메라 위치를 같이 관리 → TF 로 다른 노드가 씀 (`mobile_robot_description`) |
| 7 | **공식 지원** | 우리가 만든 서버를 우리가 유지 | 로보티즈가 유지·업데이트하는 드라이버 (jazzy 지원) |

> 팀 관점에서 제일 큰 이유는 **2번**: 팔을 쓰는 팀원이 우리 소켓 규칙을 배울 필요 없이 ROS 표준만 알면 된다.

---

## 3. 조심할 것 (바꾸기 전에 확인)

| 위험 | 왜 문제 | 어떻게 확인 |
|---|---|---|
| **꺼질 때 팔 힘이 빠지나** | home 이 아닌 자세에서 힘이 빠지면 팔이 떨어져 부딪힘 (결정 기록 D10) | 드라이버 종료 동작을 **팔을 home 에 두고** 먼저 확인. 확인 전엔 팔을 움직이지 않음 |
| **지금 기능을 빠짐없이 옮기기** | 아래 4장 표의 기능 중 하나라도 빠지면 안전 장치가 사라짐 | 기능마다 대응 방법을 정하고 테스트 |
| **팔 경계(±100 뒤집힘)** | 새 드라이버에서도 같은 사고 가능 | 다음 순서 3-1 (캘리브레이션 재확인)을 **먼저** |
| **보정·경로 숫자 단위** | 지금 저장된 경로(`~/tray_seq.json`)는 LeRobot 단위(±100). 표준은 라디안 | 변환 함수 + 몇 점을 저속으로 대조 |

---

## 4. 지금 팔 서버가 하는 일 → 바꾼 뒤 누가 하나

| 지금 (`arm_server.py`) | 바꾼 뒤 (계획) | 비고 |
|---|---|---|
| 찍어 둔 경로 재생 (`run`, 거꾸로 `reverse`) | `joint_trajectory_controller` 에 경로 보내기 (Action) | 우리 경로 파일 → 경로 메시지로 바꾸는 작은 노드 |
| 관절 위치·상태 | `joint_state_broadcaster` → `/joint_states` | 표준 |
| 그리퍼 열기·쥐기 (쥐기 600 → 버티기 350 mA) | 그리퍼 컨트롤러 + 전류 설정 | 로보티즈 OMX 설정 참고, **전류 조절 방식 확인 필요** |
| 관절 전류 읽기 (당김 감지) | 드라이버의 다이나믹셀 상태 토픽·상태 인터페이스 | 읽을 수 있는 값 목록 확인 필요 |
| 모터별 힘 켜기·끄기 | 드라이버의 토크 서비스 | |
| 범위 밖·한 바퀴 회전 거부, 부딪힘 감지 | URDF 관절 한계 + **우리 안전 노드**(그대로 옮김) | 표준이 다 해 주지 않음 |
| 꺼질 때 home 이 아니면 힘 유지 | **확인 필요** (3장 첫 줄) | 가장 중요 |
| `/arm/state` 글자 상태 | 우리 노드가 계속 내보냄 (값 유지) | 다른 모듈이 안 깨지게 (`INTERFACES.md`) |

---

## 5. 진행 순서

1. 팔 경계 근본 해결 (캘리브레이션 재확인, 다음 순서 3-1)
2. **별도 브랜치**에서 로보티즈 OMX bringup 을 그대로 띄워 보기 (우리 코드 없이): 관절 상태가 보이는지, **종료 때 힘이 어떻게 되는지**
3. 장착 위치 URDF (`mobile_robot_description`)
4. 우리 경로·그리퍼·전류·안전 기능을 4장 표대로 옮기기 → 테스트 → 저속 실기
5. main 은 지금 방식으로 시연용 유지, 다 확인되면 교체

---

## 6. 자료 (공식)

| 무엇 | 주소 |
|---|---|
| 로보티즈 OMX·OpenMANIPULATOR ROS 2 패키지 (jazzy 브랜치) | https://github.com/ROBOTIS-GIT/open_manipulator |
| 로보티즈 공식 ros2_control 다이나믹셀 드라이버 | https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface |
| 로보티즈 Physical AI Tools (ROS 2 + LeRobot 모방학습) | https://github.com/ROBOTIS-GIT/physical_ai_tools |
| 다이나믹셀 SDK (드라이버가 씀) | https://github.com/ROBOTIS-GIT/DynamixelSDK |
| ros2_control 공식 문서 (jazzy, 시작하기) | https://control.ros.org/jazzy/doc/getting_started/getting_started.html |
| ros2_controllers 목록 (경로·그리퍼 컨트롤러 등) | https://control.ros.org/jazzy/doc/ros2_controllers/doc/controllers_index.html |
| ros2_control 저장소 | https://github.com/ros-controls/ros2_control |
| OpenMANIPULATOR-X e-Manual (ROS 2 실행·MoveIt) | https://emanual.robotis.com/docs/en/platform/openmanipulator_x/ros_operation |
| 드라이버 문서 (설정·토픽·서비스) | https://docs.ros.org/en/jazzy/p/dynamixel_hardware_interface/ |

> 참고: 예전 커뮤니티 드라이버 `dynamixel-community/dynamixel_hardware` 는 지원 종료(deprecated)라 쓰지 않음. 로보티즈 공식 `dynamixel_hardware_interface` 를 씀.
