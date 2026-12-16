# mobile_robot_arm_control — OMX 팔을 ros2_control 로 (전환 중, 2026-12-07~)

로보티즈 공식 드라이버(`dynamixel_hardware_interface`)와 팔 모양(`open_manipulator_description`, omx_f)을 쓰되,
**실행·설정은 우리 것**. 이유와 단계: `docs/ENGINEERING_LOG.md` D23, 배경: `docs/WHY_ROS2_CONTROL.md`.

| 로보티즈 omx_f.launch.py | 우리 arm_control.launch.py |
|---|---|
| 켜자마자 정해진 자세로 움직임 (joint_trajectory_executor) | 명령이 와야만 움직임. 움직이는 컨트롤러는 `motion:=true` 일 때만 |
| 모터 EEPROM(동작 모드·위치 한계·이동 방식)을 덮어씀 | 아무것도 안 씀 (LeRobot 이 맞춘 값 그대로 → 둘을 번갈아 써도 됨) |
| 켤 때 힘이 들어간 모터의 힘을 뺌 (`disable_torque_at_init: true`) | 힘이 들어가 있으면 빼지 않고 멈춤 |
| 켜면 힘 ON | 기본 힘 OFF (`torque:=true` 일 때만) |

**힘 규칙 (지금 팔 서버와 같음: home 이면 힘 OFF, 아니면 유지)**
- 원래 드라이버는 꺼질 때(Ctrl+C) 모든 모터 힘을 뺀다 → home 이 아니면 팔이 떨어짐. 로보티즈 이슈 #102 로 요청돼 있지만 아직 해결 안 됨.
- 그래서 **우리 패치**(`patches/dhi-torque-off-on-stop.patch`, 약 30줄)를 드라이버에 적용한다:
  - `torque_off_on_stop: false` → 꺼질 때 힘 유지 (Ctrl+C·deactivate·드라이버 종료)
  - 힘을 빼는 서비스 `set_dxl_data`(값을 쓰기 전에 힘을 끄고 안 켬)·`reboot_dxl` 은 거절
  - 힘을 다시 켤 때 목표 = 지금 자세로 먼저 맞춤 (손으로 움직인 뒤 켜도 튀지 않게)
- 힘 빼기: `ros2 run mobile_robot_arm arm_torque off` → **home 일 때만** 뺌, 아니면 거절. `arm_torque status` 로 확인.
- 힘이 남은 채(home 이 아닌 채) 꺼졌다면: 다음에 켤 때 드라이버가 시작을 거절함(`disable_torque_at_init: false`) = 팔은 계속 버팀.
  이때는 **손으로 팔을 받치고** `[il venv] python mobile_robot_arm/scripts/tray_teach.py off` 로 힘을 빼고 천천히 home 에 내려놓는다.
- 전원(12V)이 끊기면 어떤 소프트웨어도 못 막음 → 전원은 home 에서 힘을 뺀 뒤에만 끈다.

## 설치 (노트북, 한 번)
```bash
# 로보티즈 저장소는 작업공간 밖에 받고, 필요한 패키지만 src 에 연결 (open_manipulator 의 MoveIt·Gazebo 패키지가 빌드에 끼지 않게)
mkdir -p ~/robotis_src && cd ~/robotis_src
git clone -b jazzy https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/dynamixel_interfaces.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/open_manipulator.git
# 우리 패치 (꺼질 때 힘 유지) — 꼭 적용
cd ~/robotis_src/dynamixel_hardware_interface && git apply ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm_control/patches/dhi-torque-off-on-stop.patch
cd ~/vicpinky_ws/src
ln -s ~/robotis_src/DynamixelSDK/dynamixel_sdk ~/robotis_src/dynamixel_interfaces \
      ~/robotis_src/dynamixel_hardware_interface ~/robotis_src/open_manipulator/open_manipulator_description .
cd ~/vicpinky_ws && source /opt/ros/jazzy/setup.bash
sudo apt install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro
rosdep install --from-paths src/dynamixel_hardware_interface src/open_manipulator_description src/vicpinky_voice/mobile_robot_arm_control --ignore-src -y
colcon build --packages-up-to mobile_robot_arm_control && source install/setup.bash
```

### 패치가 바뀌었을 때 (예: 12-07 힘 상태 버그 수정)
```bash
cd ~/robotis_src/dynamixel_hardware_interface && git checkout -- . && git apply ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm_control/patches/dhi-torque-off-on-stop.patch
cd ~/vicpinky_ws && colcon build --packages-up-to mobile_robot_arm_control mobile_robot_bringup && source install/setup.bash
```
이름공간: 팔 ros2_control 은 `/omx` 아래 (`/omx/joint_states`, `ros2 control list_controllers -c /omx/controller_manager`).

## 단계
| 단계 | 명령 | 팔 힘 |
|---|---|---|
| 0 가짜 하드웨어 | `ros2 launch mobile_robot_arm_control arm_control.launch.py mock:=true rviz:=true` | 없음 |
| 1 읽기만 | `ros2 launch mobile_robot_arm_control arm_control.launch.py rviz:=true` (robot 끔) | OFF |
| 2 home 에서 힘만 | `torque:=true` | ON (home) |
| 3 천천히 움직이기 | `torque:=true motion:=true` | ON |

4단계 (팔 기능 전체, 실기 전): `robot arm_backend:=ros2_control` → 이 실행 파일(힘 ON·경로 컨트롤러) + `arm_node`(예전 arm_server 규칙) 가 같이 켜짐. 임무·음성은 그대로.

3단계 움직이기 (다른 터미널): `ros2 run mobile_robot_arm arm_move nudge joint1 0.15` → `arm_move path pick_driver` (공구는 빼 두고).
속도·모양은 지금 팔 서버와 같음(점마다 멈췄다 출발, 20 단위/s, 천천히 5), 모터 자체 속도 상한 30 rpm(RAM, `Profile Velocity`), 시작점이 18° 넘게 멀면 거부, Ctrl+C = 그 자리에 멈춤.

관절 이름: `joint1`=shoulder_pan … `joint5`=wrist_roll, `gripper_joint_1`=gripper. 단위 변환: `mobile_robot_arm/joint_units.py` (LeRobot ±100 = ±π rad).
