#!/usr/bin/env bash
# 팀 서버와 한 사이클 — 노트북 터미널 하나 (12-16). 빅핑키 bringup 은 따로.
# 별칭:  echo "alias gongubot='bash ~/vicpinky_ws/src/vicpinky_voice/scripts/team_up.sh'" >> ~/.bashrc
# 하는 일: 환경 켜기 → 남은 robot_state_publisher(노트북 제조사 URDF, D130) 끄기 → 아래 카메라 찾기 → team.launch.xml
set -eo pipefail
source ~/venvs/mobile_robot/bin/activate
source ~/vicpinky_ws/install/setup.bash
if pgrep -f "lib/robot_state_publisher/robot_state_publisher" >/dev/null; then
  echo "⚠️ 노트북에 robot_state_publisher 가 떠 있음 (빅핑키 TF 를 덮어씀, D130) → 끔"
  pkill -INT -f "lib/robot_state_publisher/robot_state_publisher" || true
  sleep 1
fi
CAM=""
for i in 1 2 3 4 5; do
  CAM=$(readlink -f /dev/v4l/by-id/usb-Sonix*Lenovo*-video-index0 2>/dev/null || true)
  [[ $CAM == /dev/video* ]] && break
  echo "📷 아래 카메라(Lenovo) 찾는 중… ($i/5)"
  sleep 2
done
if [[ $CAM != /dev/video* ]]; then
  echo "⛔ 아래 카메라(Lenovo) 없음 — USB 확인"; exit 1
fi
echo "📷 아래 카메라 $CAM · 도메인 ${ROS_DOMAIN_ID:-?} · 켠 뒤 RViz 에서 2D Pose Estimate"
exec ros2 launch mobile_robot_bringup team.launch.xml video_device:="$CAM" "$@"
