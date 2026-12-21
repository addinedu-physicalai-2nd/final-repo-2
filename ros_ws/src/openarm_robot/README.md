# openarm_robot — 공구 적재 모듈 (OpenArm 양팔)

ROS_DOMAIN_ID 51. 4층 구조: 위층은 아래층을 부르기만 하고, 아래층은 위층을 모른다.
main_service 명령 (factory_interfaces/README.md 표):
- `pick_tool(tool)` — 왼팔 ACT 로 공구를 집어 오른팔 트레이에 놓고, 트레이 든 채 `right_receive` 에서 대기 (12-21, `pick_stop_receive: true`. false = 예전처럼 바로 `right_cart_omx` 까지)
- `tray_out` — `right_receive` → 트레이를 오른쪽(모바일 쪽, `right_cart_omx`)으로 빼고 대기 → 모바일 OMX 가 집어 감. main 이 모바일 도킹이 끝난 뒤 보냄 (`scenario1_run.py --cart-only --cart-exit ''`)
- `tray_home` — 트레이를 거치대에 다시 놓고 그리퍼 열고 `right_standby`
- `hang_tool(tool, slot 2)` — 오른팔 IK 로 모바일 보조슬롯 공구를 집어(`right_take_before`) `right_hang_start` → 걸기 ACT v2 (`take_to_hang.py --hang`, 12-21)
link_node 가 받아 task_runner(RunTask action) 로 넘기고, task_runner 는 실물 검증한 스크립트(`~/dev_ws/edu_openarm` 의 scenario1_run.py · tray_grasp_demo.py · hang_demo.py, 원본은 `openarm_robot_tools/scripts/demo/`)를 실행한다.

```
openarm_robot/
├─ openarm_robot/               [cmake]  묶음 패키지 (이것 하나 빌드하면 전부)
├─ openarm_robot_bringup/       [cmake]  ④ launch/ (devices·openarm) + config/openarm_robot.yaml
├─ openarm_robot_interfaces/    [cmake]  RunTask.action, LoadTool.action(예전), PolicyRun.action, ArmMove.action
├─ openarm_robot_link/          [C++]    ① main_service TaskCommand ↔ RunTask, TaskEvent·ModuleState 보고
├─ openarm_robot_mission/       [C++]    ② (예전) 공구 적재 1~8단계 상태머신. launch mission:=true 일 때만
├─ openarm_robot_tools/task_runner [Python] ② main 명령 → 데모 스크립트 실행 (stage 는 '@@stage' 줄로)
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
