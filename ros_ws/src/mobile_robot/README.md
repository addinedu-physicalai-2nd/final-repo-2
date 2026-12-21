# gongubot_mobile_robot — 공구봇 이동 로봇 모듈 (빅핑키 + OMX)

공장 보조 로봇 팀 프로젝트(공구봇) 중 **이동 로봇** 모듈. 음성으로 부르면 다가와서 공구를 건네고, 트레이를 받쳐 준다.

```
gongubot_mobile_robot/
├─ mobile_robot/              묶음 패키지 (이것 하나 빌드·설치하면 전부 따라옴)
├─ mobile_robot_bringup/      launch/ + config/mobile_robot.yaml (조정값)
├─ mobile_robot_interfaces/   메시지·액션 (PersonTarget, ArmWaypoint, ArmRun)
├─ mobile_robot_common/       거리·손 계산, 라이다 읽기, 날짜별 로그 (다들 이걸 씀)
├─ mobile_robot_voice/        STT·TTS·명령 해석 (호출어 "핑키야")
├─ mobile_robot_perception/   카메라·자세 인식 (YOLO-pose)
├─ mobile_robot_approach/     이리 와 (카메라 방향 + 라이다 거리)
├─ mobile_robot_safety/       바퀴 중재: 표준 twist_mux 설정 + wheel_guard (멈춤·팔 잠금, 브레이크, 막힘 알림)
├─ mobile_robot_arm/          arm_node (/arm/* 서비스·/arm/run 액션) + 예전 팔 서버(LeRobot)
├─ mobile_robot_arm_control/  팔 ros2_control: 로보티즈 드라이버(+우리 패치) 설정·컨트롤러, 이름공간 /omx
├─ mobile_robot_mission/      가져와줘 임무 (상태 머신)
├─ mobile_robot_calibration/  give_setup·give_sweep·reach_measure·pull_probe
├─ mobile_robot_tools/        robot 명령·사건 콘솔·녹화기
├─ docs/                      TEAM_GUIDE(팀원용 시작), INTERFACES(주고받는 이름), WHY_ROS2_CONTROL(팔 전환 이유), ENGINEERING_LOG(결정 기록), PRINCIPLES(원리), NEXT_SESSION(작업 메모), IL_PLAN(모방학습)
├─ scripts/                   udev 규칙, 카메라 비교 같은 일회성 도구
└─ .github/workflows/ci.yml   올릴 때마다 자동 테스트·빌드
```

**팀원은 여기부터**: [`docs/TEAM_GUIDE.md`](docs/TEAM_GUIDE.md) → [`docs/INTERFACES.md`](docs/INTERFACES.md)

## 공통 환경
- Ubuntu 24.04, ROS 2 Jazzy, ROS_DOMAIN_ID 52
- 전용 venv `~/venvs/mobile_robot` (`--system-site-packages`, `pip install --user` 쓰지 않기)

```bash
python3 -m venv --system-site-packages ~/venvs/mobile_robot
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws/src/vicpinky_voice     # 내 저장소. 팀 저장소로 받았으면 final-repo-2/ros_ws/src/mobile_robot
pip install -r mobile_robot_voice/requirements.txt
pip install -r mobile_robot_perception/requirements.txt
```
팔 학습 모델(정책)은 따로 `~/venvs/il_ros` 에서 돕니다. LeRobot 소스(`~/il_ws/src/lerobot`, v0.4.4)를 먼저 받은 뒤
`bash mobile_robot_arm/scripts/setup_il_ros_env.sh` 로 만듭니다. 이 노트북 한 대(빅핑키에 USB로 연결)에서만 실행하는 구조입니다.

## 빌드
`sudo apt install ros-jazzy-twist-mux` 와 팔 드라이버 설치([`mobile_robot_arm_control/README.md`](mobile_robot_arm_control/README.md) '설치', 패치 포함)가 필요합니다.
**꼭 `mobile_robot` venv를 켠 상태에서 `python -m colcon`으로 빌드**합니다. venv 없이 빌드하면 음성·카메라 노드가 시스템 파이썬으로 바뀌어 켜자마자 꺼집니다 (12-07 실제로 겪음).
```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws
python -m colcon build --packages-up-to mobile_robot      # 묶음 패키지 하나로 전부
source install/setup.bash
```

## 한 번에 실행 [노트북]
빅핑키 bringup(모터·라이다)은 빅핑키에서 따로 켜고 (`[빅핑키] ros2 launch vicpinky_bringup bringup.launch.xml`), 노트북은 이것 하나로 팔(ros2_control) + 음성(듣기·해석·말하기) + 카메라 + 이리 와 + 손 건네기까지 켭니다.
```bash
source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash
robot                                                                              # 기본: 팔·음성·카메라·이리 와·손 건네기 전부, 터미널엔 준비 점검과 사건만
robot dry_run:=true                                                                # 바퀴 명령 없이 시험
ros2 launch mobile_robot_bringup robot.launch.xml verbose:=true                    # 모든 노드 로그를 터미널에
# ~/.bashrc:  alias robot='source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash && ros2 run mobile_robot_tools robot'
# 1초마다 숫자(당김 대기·그리퍼 온도·인식 속도):  tail -f ~/robot_logs/$(date +%Y%m%d)/mission.log
```
- Ctrl+C 한 번이면 전부 꺼집니다. 팔이 home 이면 힘을 빼고, 아니면 그 자리에서 힘을 유지합니다
- 팔은 기본이 ros2_control. 예전 LeRobot 팔 서버는 `robot arm_backend:=lerobot` (그 전에 `python3 mobile_robot_arm/scripts/pan_front.py --undo`: 정면 건넴 자세가 예전 범위 밖)
- 옵션: `arm:=false`(팔 없이), `tts_engine:=espeak`, `stt_device:=cpu stt_model:=small`, `arm_speed:=1.2`, `support_end:=6`

## 테스트
```bash
python3 -m pytest -q tests        # 저장소 맨 위에서, ROS·팔 없이
```
GitHub 에 올리면 자동으로 테스트 + ROS 2 Jazzy 빌드가 돕니다 (Actions 탭).

라이선스: Apache-2.0
