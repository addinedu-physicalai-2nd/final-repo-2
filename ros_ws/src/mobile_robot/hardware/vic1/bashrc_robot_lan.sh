# >>> robot-lan (12-16 D126) >>>  — 빅핑키(vic1) ~/.bashrc 끝에 붙임
# 랜선이 꽂혀 있으면 ROS 2 를 랜선으로만 (빠르고 끊김 없음), 빠져 있으면 와이파이(기본). 꽂거나 뺀 뒤엔 새 터미널에서 bringup
if [ "$(cat /sys/class/net/eth0/carrier 2>/dev/null)" = "1" ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_lan.xml
  export FASTDDS_DEFAULT_PROFILES_FILE=~/fastdds_lan.xml
  echo "🔌 ROS 2: 랜선 (192.168.100.2)"
else
  unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
  echo "📶 ROS 2: 와이파이 (랜선 없음)"
fi
# <<< robot-lan <<<
