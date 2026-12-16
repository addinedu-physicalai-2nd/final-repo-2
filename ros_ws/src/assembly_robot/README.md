# assembly_robot — 조립 셀 모듈 (OMX 양팔)

ROS_DOMAIN_ID 52. 4층 구조: 위층은 아래층을 부르기만 하고, 아래층은 위층을 모른다.

```
assembly_robot/
├─ assembly_robot/               [cmake]  묶음 패키지 (이것 하나 빌드하면 전부)
├─ assembly_robot_bringup/       [cmake]  ④ launch/ + config/assembly_robot.yaml
├─ assembly_robot_interfaces/    [cmake]  PolicyRun.action, ArmMove.action, DetectSlots.srv
├─ assembly_robot_arm_control/   [cmake]  ④ ROBOTIS 팔로워 런치 ×2 (도메인 96/97)
├─ assembly_robot_link/          [C++]    ① 서버 명령 + Local HMI(HTTP/WS)
├─ assembly_robot_mission/       [C++]    ② 조립 1~8단계 상태머신
├─ assembly_robot_arm/           [C++]    ③ IK 집기·준비 자세·완성품 칸 위로·그리퍼 (arm_core + arm_node)
├─ assembly_robot_policy/        [Python] ③ ACT 정책 실행 (추론 서버는 scripts/, il_venv)
├─ assembly_robot_perception/    [C++]    ③ 카메라 3대 영상, 탑캠 칸 판정
├─ assembly_robot_tools/         [Python] 옆: robot_cli, 녹화·변환 스크립트
├─ assembly_robot_voice/         [Python] 옆: 안내 음성 (mission 이벤트 → /robot/say → 스피커)
├─ docs/  scripts/  tests/
```

| 층 | 패키지 |
|---|---|
| ① 입구 | link |
| ② 임무 | mission |
| ③ 기술 | arm, policy, perception |
| ④ 장치 | arm_control, bringup |

## 빌드
```bash
source /opt/ros/jazzy/setup.bash
cd ros_ws
colcon build --packages-up-to assembly_robot
source install/setup.bash
ros2 launch assembly_robot_bringup assembly.launch.xml
```


기존 Python 에서 옮긴 내용, 인터페이스, 실행 순서, 로봇 없이 시험하는 법: [docs/porting.md](docs/porting.md)
