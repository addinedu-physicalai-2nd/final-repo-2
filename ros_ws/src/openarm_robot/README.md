# openarm_robot — 공구 적재 모듈 (OpenArm 양팔)

ROS_DOMAIN_ID 51. 4층 구조: 위층은 아래층을 부르기만 하고, 아래층은 위층을 모른다.
main_service 가 `load_tool(tool)` 을 보내면 왼팔이 ACT 로 공구를 집어 오른팔 서빙판에 놓고, 오른팔이 도킹한 모바일 칸에 붓는다.

```
openarm_robot/
├─ openarm_robot/               [cmake]  묶음 패키지 (이것 하나 빌드하면 전부)
├─ openarm_robot_bringup/       [cmake]  ④ launch/ (devices·openarm) + config/openarm_robot.yaml
├─ openarm_robot_interfaces/    [cmake]  LoadTool.action, PolicyRun.action, ArmMove.action
├─ openarm_robot_link/          [C++]    ① main_service TaskCommand ↔ LoadTool, TaskEvent·ModuleState 보고
├─ openarm_robot_mission/       [C++]    ② 공구 적재 1~8단계 상태머신 (양팔 겹치기)
├─ openarm_robot_arm/           [C++]    ③ 저장 자세 이동·Cartesian(move_group 서비스, 서빙판 기울기 유지)·붓기·그리퍼·컨트롤러 전환
├─ openarm_robot_policy/        [Python] ③ 왼팔 ACT 집기 (교안 openarm_lerobot policy 를 .venv_lerobot 에서)
├─ openarm_robot_perception/    [C++]    ③ 외부 top 캠 영상, OpenCV (적재 확인은 TODO)
├─ openarm_robot_tools/         [Python] 옆: robot_cli + scripts/ (save_pose, pose_tuner, cartesian, orchestrator …)
├─ docs/  tests/
```

| 층 | 패키지 |
|---|---|
| ① 입구 | link |
| ② 임무 | mission |
| ③ 기술 | arm, policy, perception |
| ④ 장치 | bringup (하드웨어는 교안 `~/dev_ws/edu_openarm` 의 openarm_bringup·openarm_moveit·openarm_safety) |

학습(ACT)은 LeRobot 이 파이썬 전용이라 policy 만 Python, 제어 쪽(link·mission·arm·perception)은 C++. 사람이 직접 쓰는 도구(tools)는 Python.
Python 으로 짰던 첫 버전은 git 이력의 첫 커밋에 있음.

## 빌드 (로봇 PC)
교안 워크스페이스 위에 겹쳐서(overlay) 빌드한다. 교안 패키지(openarm_bringup 등)는 실행할 때만 필요.
```bash
source ~/dev_ws/edu_openarm/install/setup.bash      # /opt/ros/jazzy 까지 같이 불러옴
cd ~/dev_ws/Project/final-repo-2/ros_ws
colcon build --symlink-install --packages-up-to openarm_robot
source install/setup.bash
```

## 실행
```bash
# 0) CAN·모터 확인 (can_fd.sh, motor_check — 16개 응답)
# 1) 장치: bringup(forward) + 양팔 JTC inactive 로드 + MoveIt   (계속 켜 둠)
ros2 launch openarm_robot_bringup devices.launch.py
# 2) 상위 노드: link · mission · arm · policy
ros2 launch openarm_robot_bringup openarm.launch.xml
# 3) main_service 없이 시험
ros2 run openarm_robot_tools robot_cli load hammer
```
**처음 실행 전에** `config/openarm_robot.yaml` 의 MoveIt 이름(`base_frame`, `group_left/right`, `tcp_left/right`)을 교안 값과 맞출 것:
`grep -n "BASE_FRAME\|group\|tcp" ~/dev_ws/edu_openarm/src/openarm_moveit/openarm_moveit/robot.py`

저장 자세와 yaml 값은 실행할 때 읽어서, 바꿔도 다시 빌드할 필요 없음 (C++ 코드를 고칠 때만 빌드).
저장 자세는 그대로 `~/openarm_poses.yaml` (save_pose.py). 필요: left_start, left_handover, right_receive, right_cart_above / 선택: right_decline, left_release_exit, right_standby

기존 스크립트에서 옮긴 내용, 인터페이스, 로봇 없이 시험하는 법: [docs/porting.md](docs/porting.md)
