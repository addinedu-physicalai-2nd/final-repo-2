#!/bin/bash
# mobile_check (12-19): 켜기 전·문제 생겼을 때 한 번에 확인 (읽기만, 아무것도 움직이지 않음)
ok()  { echo "  OK     $*"; }
bad() { echo "  안 됨  $*"; }
cam() {  # 이름 일부 → /dev/videoN (index 0 인 것)
  for f in /sys/class/video4linux/video*; do
    grep -q "$1" $f/name 2>/dev/null && [ "$(cat $f/index)" = 0 ] && { echo /dev/$(basename $f); return; }
  done
}
echo "------------ USB ------------"
[ -e /dev/omx_follower ] && ok "팔 (팔로워) $(readlink -f /dev/omx_follower)" || bad "팔 없음 → 12V·USB (USB 먼저, 그다음 12V)"
for n in "Lenovo:아래 카메라 (도킹)" "HCAM01N:위 카메라 (트레이)" "Innomaker:손목 카메라"; do
  d=$(cam "${n%%:*}"); [ -n "$d" ] && ok "${n##*:} $d" || bad "${n##*:} 없음 → USB"
done
echo "------------ 연결 ------------"
(ping -c1 -W1 vic1.local || ping -c1 -W1 vic1) >/dev/null 2>&1 && ok "vic1 (빅핑키)" || bad "vic1 안 됨 (주차 시험이면 괜찮음)"
if [ -n "$MAIN_URL" ]; then
  curl -s -m 2 "$MAIN_URL/api/state" >/dev/null && ok "메인 서버 $MAIN_URL" || bad "메인 서버 $MAIN_URL 안 됨 (화면 상판 칸은 '모름')"
else
  bad "MAIN_URL 없음 (mobile_aliases.sh 맨 위)"
fi
V1=$(timeout 2 getent ahostsv4 vic1.local 2>/dev/null | awk '$1 ~ /^192\.168\.0\./ {print $1; exit}')
if [ -n "$V1" ]; then
  [[ ";$ROS_STATIC_PEERS;" == *";$V1;"* ]] && ok "vic1 주소 $V1 = ROS_STATIC_PEERS" || bad "vic1 주소 $V1 인데 ROS_STATIC_PEERS=$ROS_STATIC_PEERS → 새 터미널을 열면 맞춰짐"
fi
echo "  · ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-?} (모바일 = 53)"
if [ -f ~/.ros/mobile_up.pids ]; then
  echo "------------ 노드 (mobile_up 켜져 있음) ------------"
  source ~/vicpinky_ws/install/setup.bash 2>/dev/null
  NL=$(timeout 8 ros2 node list --no-daemon --spin-time 3 2>/dev/null)
  for n in mobile_robot_link mission_node arm_node mobile_robot_hmi go_area_server twist_mux wheel_guard policy_executor tts_node; do
    echo "$NL" | grep -q "/$n$" && ok "$n" || bad "$n 없음"
  done
  echo "$NL" | grep -q "il_policy\|policy_node" && ok "정책 노드" || bad "정책 노드 없음 (~/robot_logs/mobile_latest/policy.log)"
  TL=$(timeout 8 ros2 topic list --no-daemon --spin-time 2 2>/dev/null)
  echo "$TL" | grep -q "^/scan_filtered$" && ok "라이다 (vic1 bu)" || echo "  · 라이다 없음 (vic1 bu 안 켬)"
  echo "  · /cmd_vel 보내는 노드 (twist_mux 하나여야 함):"
  timeout 5 ros2 topic info /cmd_vel -v 2>/dev/null | grep -A1 "Node name" | grep -E "Node name|namespace" | grep "Node name" | sed 's/^/      /'
fi
