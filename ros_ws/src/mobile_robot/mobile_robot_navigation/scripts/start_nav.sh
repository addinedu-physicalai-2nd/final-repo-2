#!/bin/bash
# 팀 맵으로 Nav2 켜기 (vic1, 도메인 53). bringup 을 먼저 켠 뒤.
#   ros2 run mobile_robot_navigation start_nav.sh
# vic2 팀원 묶음은 도메인 60 이었음 — 우리(vic1·노트북)는 53 (팀 구조: 50 서버·51 오픈암·52 조립·53 모바일)
WANT=${WANT_DOMAIN:-53}
if [ "${ROS_DOMAIN_ID:-0}" != "$WANT" ]; then
  echo "⚠️ ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-없음} → $WANT 이어야 함 (export ROS_DOMAIN_ID=$WANT 후 다시)"; exit 1
fi
PARAMS=${PARAMS:-$HOME/maps/nav2_safe_vic1.yaml}
if [ ! -f "$PARAMS" ]; then
  echo "⚠️ 수정본 설정이 없음: $PARAMS → 먼저 ros2 run mobile_robot_navigation make_nav2_safe.sh"; exit 1
fi
exec ros2 launch mobile_robot_navigation navigation.launch.xml params_file:="$PARAMS" "$@"
