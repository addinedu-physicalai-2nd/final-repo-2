# OMX 팔 명령 모음 (12-18). ~/.bashrc 에 한 줄:  source ~/vicpinky_ws/src/vicpinky_voice/scripts/arm_aliases.sh
# venv 는 명령 안에서만 켬 (괄호 = 하위 셸) → 터미널 환경이 섞이지 않음. 모르면 arm_help
_ARM_SRC=~/vicpinky_ws/src/vicpinky_voice
_ARM_SC=$_ARM_SRC/mobile_robot_arm/scripts

# ── 확인·조종 (LeRobot, 팔 노드는 꺼 둘 것: 같은 포트) ──
arm_check()  { ls -l /dev/omx_follower /dev/omx_leader; }                       # 두 팔 USB 연결 확인 (읽기만)
arm_teleop() { ( source ~/venv/il/bin/activate && lerobot-teleoperate \
  --robot.type=omx_follower --robot.port=/dev/omx_follower --robot.id=omx_follower_arm \
  --teleop.type=omx_leader --teleop.port=/dev/omx_leader --teleop.id=omx_leader_arm ); }   # 리더로 팔로워 (그리퍼도 리더 그대로)
arm_grip()   { ( source ~/venv/il/bin/activate && python $_ARM_SC/grip_teleop.py "$@" ); }   # 리더로 조종 + 리더를 쥐면 팔로워 꽉 쥐기 (저장 없음)
arm_cam()    { ( source ~/venvs/mobile_robot/bin/activate && python -I $_ARM_SC/il_cam.py ); }   # 위 카메라를 기준 사진에 맞추기 (s 누르지 말 것)

# ── 경로 찍기 (tray_teach, LeRobot) ──
arm_list()   { ( source ~/venv/il/bin/activate && python $_ARM_SC/tray_teach.py list ); }          # 저장된 경로 보기
arm_teach()  { ( source ~/venv/il/bin/activate && python $_ARM_SC/tray_teach.py teach "$@" ); }    # arm_teach <이름>  (Enter 저장, c 꽉 쥐기, o 열기, u 취소, q 끝)
arm_go()     { ( source ~/venv/il/bin/activate && python $_ARM_SC/tray_teach.py go "$@" ); }       # arm_go <이름> <번호>  (1부터: 1 = home, 0 이나 음수는 끝에서부터 → 쓰지 말 것)
arm_play()   { local sp=(--speed 1.5); [[ " $* " == *" --speed "* ]] && sp=()   # 기본 1.5배 (12-18 사용자), --speed 주면 그 값
  ( source ~/venv/il/bin/activate && python $_ARM_SC/tray_teach.py play "$@" "${sp[@]}" ); }   # arm_play <이름> [--step] [--speed 0.5]
arm_off()    { ( source ~/venv/il/bin/activate && python $_ARM_SC/tray_teach.py off ); }           # 팔 힘 빼기 (손으로 받칠 것)

# ── 모방학습 녹화·시험 (ROS 방식: 터미널 A = arm_hw, 터미널 B = 아래) ──
arm_hw()     { ros2 launch mobile_robot_arm_control il_hw.launch.py "$@"; }      # 터미널 A: 리더+팔로워 ros2_control (팔로워 home 에서)
_arm_il()    { ( source ~/venvs/il_ros/bin/activate && cd $_ARM_SRC && \
  export PYTHONPATH=$_ARM_SRC/mobile_robot_arm:$PYTHONPATH && "$@" ); }
arm_rec()      { _arm_il python3 $_ARM_SC/il_record_ros.py --tool "$1" --slot "$2" -n "${3:-15}" "${@:4}"; }  # arm_rec <공구> <칸> [개수]
arm_rec_test() { _arm_il python3 $_ARM_SC/il_record_ros.py --tool "$1" --slot "$2" --test "${@:3}"; }      # 저장 없이 연습
arm_run()      { _arm_il python3 $_ARM_SC/il_run_ros.py --model "$1" --tool "$2" --slot "$3" "${@:4}"; }   # arm_run <모델> <공구> <칸>
arm_home()     { _arm_il python3 $_ARM_SC/il_record_ros.py --go-home; }                                    # 멈춘 자리 → 위로 → home → 힘 빼기

# ── 임무로 돌리기 (터미널 1 robot_arm, 2 arm_exec, 3 arm_policy, 4 아래 명령) ──
arm_exec()   { ros2 run mobile_robot_policy_executor policy_executor; }           # 정책 실행기 (C++)
arm_policy() { local s3=(); [ -d ~/il_models/act_grasp_slot3/060000 ] && s3+=(--slot3-hammer ~/il_models/act_grasp_slot3/060000 --slot3-axe ~/il_models/act_grasp_slot3/060000)
  [ -d ~/il_models/act_grasp_slot3_driver/060000 ] && s3+=(--slot3-driver ~/il_models/act_grasp_slot3_driver/060000)   # 12-19: 3번 칸(트레이) 공구별, 도끼 = 망치 가중치
  _arm_il env HF_HUB_OFFLINE=1 python3 $_ARM_SC/il_policy_node.py \
  --slot1 "${1:-$HOME/il_models/act_grasp_slot1/060000}" --slot2 "${2:-$HOME/il_models/act_grasp/060000}" "${s3[@]}" "${@:3}"; }   # 칸별 모델 (+ 3번 칸 공구별)
arm_move()   { ros2 topic pub --once /mission/request std_msgs/msg/String \
  "{data: '{\"cmd\":\"move\",\"tool\":\"${1:-axe}\",\"from\":${2:-1},\"to\":${3:-2}}'}"; }   # arm_move <공구> <from> <to>
arm_take()   { ros2 topic pub --once /mission/request std_msgs/msg/String \
  "{data: '{\"cmd\":\"take\",\"tool\":\"${1:-hammer}\",\"from\":3,\"to\":${2:-1}}'}"; }   # arm_take <공구> [넣을 칸]: 트레이에서 받아 들고 기다림 (12-19)
arm_confirm() { ros2 topic pub --once /mission/request std_msgs/msg/String "{data: '{\"cmd\":\"confirm\"}'}"; }   # 트레이 치웠음 (= 메인 confirm)
arm_stop()   { ros2 topic pub --once /mission/request std_msgs/msg/String "{data: '{\"cmd\":\"home\"}'}"; }   # 임무 멈추고 정리

arm_help() {
  cat <<'EOF'
[확인·조종]  arm_check | arm_teleop | arm_grip (쥐면 꽉) | arm_cam
[경로 찍기]  arm_list | arm_teach <이름> | arm_go <이름> <번호(1=home)> | arm_play <이름> | arm_off
[녹화·시험]  터미널A arm_hw → 터미널B arm_rec <공구> <칸> [개수] | arm_rec_test <공구> <칸> | arm_run <모델> <공구> <칸> | arm_home
[임무]       1 robot_arm policy_slots:=1,2,3 | 2 arm_exec | 3 arm_policy | 4 arm_move <공구> <from> <to> | arm_take <공구> → (들고 기다림) → arm_confirm | arm_stop
오픈암 트레이: 리더 손목 그대로 잡고 → arm_grip/arm_teach/arm_rec 뒤에 --leader-wrist 90 (팔로워 집게만 90°)
공구 3개: hammer(망치) driver(드라이버) axe(도끼)   (LeRobot 명령과 ROS 명령은 같은 팔 포트 → 동시에 켜지 말 것)
EOF
}
