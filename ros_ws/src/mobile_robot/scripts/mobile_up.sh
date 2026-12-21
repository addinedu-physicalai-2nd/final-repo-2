#!/bin/bash
# mobile_up (12-19): 모바일 로봇 노트북 쪽을 터미널 하나로 전부 켬. vic1 bringup(bu)은 따로 (주차 시험이면 안 켜도 됨).
#   1 robot   : 팔·미션·메인 연결(link)·현장 화면(hmi)·말하기·이리 와·바퀴 중재(twist_mux + wheel_guard, 하나만)
#   2 docking : 아래 카메라(이름으로 찾음) + 정밀 도킹 (mux:=false → twist_mux 는 robot 것 하나)
#   3 nav     : Nav2 Smac+RPP + 문 통과 + go_area (바퀴 명령 → /cmd_vel_nav → twist_mux)
#   4 exec    : 정책 실행기 (C++)
#   5 policy  : 정책 노드 (1·2번 칸 + 3번 칸 망치·도끼·드라이버)
# 화면에는 사건만, 전부는 ~/robot_logs/<날짜>/mobile_<시각>/ 에. 끄기: 여기서 Ctrl+C 또는 다른 터미널에서 mobile_down
# 가볍게 (12-19 17:10 실기: 노트북이 버거워 도킹 사진이 1.5 초 늦게 와 '시작점에 못 맞춤'):
#   mobile_up        RViz 끔 (위치는 화면 http://localhost:8090 에서), 나머지 전부
#   mobile_up lite   부품 나르기만: + 이리 와(앞 카메라 사람 인식) 끔, 정책 노드·실행기 안 켬 (공구 잡기 안 함)
#   mobile_up rviz   RViz 도 켬 (위치 맞출 때)
S=~/vicpinky_ws/src/vicpinky_voice
P=~/.ros/mobile_up.pids
LITE=false; RVIZ=False; ARM=true; HAND=false
for a in "$@"; do case $a in lite) LITE=true ;; rviz) RVIZ=True ;; noarm) ARM=false; LITE=true ;; hand) HAND=true ;; *) echo "모르는 옵션 $a (lite | rviz | noarm | hand)"; exit 1 ;; esac; done   # noarm (12-20): 팔 없이 주행만 · hand (12-21): 손 높이에 맞춰 내밀기
FOLLOW=true; $LITE && FOLLOW=false
[ -f $P ] && { echo "안 됨: 이미 켜져 있음 → mobile_down 먼저"; exit 1; }
source ~/venvs/mobile_robot/bin/activate 2>/dev/null
source ~/vicpinky_ws/install/setup.bash
D=~/robot_logs/$(date +%F)/mobile_$(date +%H%M%S); mkdir -p $D; ln -sfn $D ~/robot_logs/mobile_latest

CAM=$(readlink -f /dev/v4l/by-id/usb-Sonix*Lenovo*-video-index0 2>/dev/null | head -1)
[[ $CAM == /dev/video* ]] || { echo "안 됨: 아래 카메라(Lenovo) 없음 → USB 확인 (mobile_check)"; exit 1; }
$ARM && [ ! -e /dev/omx_follower ] && { echo "안 됨: 팔(팔로워) 없음 → 12V·USB 확인 (mobile_check)"; exit 1; }
if pgrep -f "lib/robot_state_publisher/robot_state_publisher" >/dev/null && ! pgrep -f vicpinky_bringup >/dev/null; then
  echo "주의: 노트북에 robot_state_publisher 가 떠 있음 (빅핑키 TF 를 덮어씀) → 끔"; pkill -INT -f "lib/robot_state_publisher/robot_state_publisher"; sleep 1
fi
[ -n "$MAIN_URL" ] || echo "주의: MAIN_URL 없음 → 화면 상판 칸은 '모름' (mobile_aliases.sh 맨 위에 5090 주소)"

start() {  # 이름, 명령 → 자기 프로세스 묶음으로 뒤에서 (끌 때 묶음째)
  setsid bash -c "$2" > $D/$1.log 2>&1 < /dev/null &
  echo "$1 $!" >> $P
}
echo "기록: $D"
echo "아래 카메라 $CAM · 도메인 ${ROS_DOMAIN_ID:-?}"
start robot "ros2 run mobile_robot_tools robot link:=true policy_slots:=1,2,3 arm_teleop:=true hand_give:=$HAND follow:=$FOLLOW hmi:=true arm:=$ARM"
sleep 4
start docking "ros2 launch mobile_robot_docking docking.launch.xml mux:=false video_device:=$CAM"
sleep 3
start nav "ros2 launch mobile_robot_navigation navigation.launch.xml cmd_vel_out:=/cmd_vel_nav rviz:=$RVIZ nav:=smac door_transit:=true"
if $LITE; then echo "가볍게: 이리 와·정책 노드 끔 (부품 나르기만)"; else
start exec "ros2 run mobile_robot_policy_executor policy_executor"
S3=""
[ -d ~/il_models/act_grasp_slot3/060000 ] && S3="--slot3-hammer $HOME/il_models/act_grasp_slot3/060000 --slot3-axe $HOME/il_models/act_grasp_slot3/060000"
[ -d ~/il_models/act_grasp_slot3_driver/060000 ] && S3="$S3 --slot3-driver $HOME/il_models/act_grasp_slot3_driver/060000"
start policy "source ~/venvs/il_ros/bin/activate && cd $S && export PYTHONPATH=$S/mobile_robot_arm:\$PYTHONPATH && \
  HF_HUB_OFFLINE=1 python3 -u $S/mobile_robot_arm/scripts/il_policy_node.py \
  --slot1 $HOME/il_models/act_grasp_slot1/060000 --slot2 $HOME/il_models/act_grasp/060000 $S3"
fi

echo "켜는 중 — 화면 http://localhost:8090 · 신호 보기: 다른 터미널 mobile_watch · 끄기: 여기서 Ctrl+C"
trap 'trap "" INT TERM; echo; echo "끄는 중 — 한 번만 누르면 됨"; bash $S/scripts/mobile_down.sh; exit 0' INT TERM
# 화면엔 사람이 알아야 할 줄만, 아이콘 없이 역할별 구분선 (12-20 log_pretty.py). 원래 기록은 $D 에 그대로
tail -n +1 -F $D/robot.log $D/nav.log $D/docking.log $D/policy.log $D/exec.log 2>/dev/null | python3 -u $S/scripts/log_pretty.py
