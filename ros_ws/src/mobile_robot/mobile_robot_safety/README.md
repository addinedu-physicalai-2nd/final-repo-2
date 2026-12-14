# mobile_robot_safety — 바퀴 명령 교통정리 (표준 `twist_mux` + `wheel_guard`)

> **12-10: wheel_guard 는 C++** (`src/wheel_guard_node.cpp`, 판단 로직 `src/mux_core.cpp` = ROS 없는 라이브러리).
> 토픽·파라미터·동작은 예전 파이썬과 같음. 파이썬(`mobile_robot_safety/mux_core.py`)은 **정답**으로 남김:
> `python3 tests/mux_golden.py` → `test/mux_golden.json` → `colcon test` 의 gtest `test_mux_core` 가 C++ 결과와 비교 (2,100번 판단이 한 글자도 같아야 통과).
> 되돌리기: `robot wheel_guard:=wheel_guard_py` (예전 파이썬 노드).

여러 노드가 보내는 바퀴 명령 중 **하나만** `/cmd_vel`로 보낸다. 고르는 건 표준 **twist_mux**, 이 패키지는 그 옆에서 잠금·브레이크·알림을 맡는다.

```
brake    ──/cmd_vel_brake───  255 ┐   (wheel_guard 전용: 잠기는 순간 0 을 0.25초)
수동조작 ──/cmd_vel_teleop──  100 │
임무     ──/cmd_vel_mission─   80 ├─▶ twist_mux ──/cmd_vel──▶ 빅핑키
다가가기 ──/cmd_vel_follow──   50 │      ▲ 잠금 3개 (std_msgs/Bool, 20Hz, timeout 0.5초)
Nav2     ──/cmd_vel_nav─────   10 ┘      │   /wheel_lock/stop        255  "멈춰" → 전부 막음
                                         │   /wheel_lock/arm_moving  255  팔이 움직이는 중 / 팔 상태 끊김 → 전부 막음
                               wheel_guard   /wheel_lock/arm_busy     60  팔 작업 중 → 다가가기·Nav2 만 막음
                               ▲ /robot/stop_lock (command_node), /arm/state (arm_bridge)
```

- 설치: `sudo apt install ros-jazzy-twist-mux`
- 설정 한 곳: [`config/twist_mux.yaml`](config/twist_mux.yaml). twist_mux 와 wheel_guard 가 **같은 파일**을 읽음
- 규칙 (twist_mux): 0.5초 안에 온 입력 중 우선순위가 가장 높은 것만 통과. 잠긴 잠금 중 가장 높은 우선순위보다 **작은** 입력은 막음
- **안전 쪽으로 실패**: 잠금은 timeout 이 있어서 wheel_guard 가 죽으면 전부 잠김. `/arm/state` 가 1초 끊기면 팔 잠금 켬 (예전 mux 는 2초 뒤 풀었음)
- 팔 상태 → 잠금: idle = 없음 / supporting·holding·stopped·error·offline = 작업 잠금 / moving_*·tracking·모르는 상태 = 전부
- `robot arm:=false` 면 팔 잠금을 안 걺. 그래도 `/arm/state` 가 들어오면 규칙대로 잠금
- 입력이 그냥 끊길 때(잠금 아님)는 0 을 보내지 않음 → 빅핑키 0.5초 타임아웃으로 섬
- 알림(보고 전용, 안전장치 아님): `🚧 바퀴 막힘: mission ← 팔이 움직이는 중`, `ros2 topic echo /cmd_vel_mux/active`. `/cmd_vel` 발행자가 0개·2개 이상이면 경고
- 판단 로직은 `mux_core.py` (ROS 없음, 테스트 `tests/test_wheel_guard.py`)

팀원 규칙
- 새 입력은 yaml `topics` 에 한 줄. 우선순위 **255 금지**(어떤 잠금으로도 못 막음), **`/cmd_vel` 에 직접 보내지 않기**(잠금 우회)
- Nav2 를 붙일 때: Nav2 출력을 `/cmd_vel_nav` 로 remap, `enable_stamped_cmd_vel: false` (Twist)
