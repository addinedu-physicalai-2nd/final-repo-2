#!/bin/bash
# mobile_down (12-19): mobile_up 으로 켠 것 끄기 + 터미널을 닫아도 뒤에 남은 모바일 노드까지 정리.
# 순서: 정책 → 실행기 → Nav2 → 도킹 → robot(팔·미션·link·화면). 팔은 home 에 둔 채 끌 것 (팔 노드가 꺼지면 힘이 빠짐).
trap "" INT
P=~/.ros/mobile_up.pids
if [ -f $P ]; then
  for n in policy exec nav docking robot; do
    p=$(awk -v n=$n '$1==n{print $2}' $P); [ -z "$p" ] && continue
    kill -0 -- -$p 2>/dev/null || { echo "· $n 이미 꺼짐"; continue; }
    echo "⏳ $n 끄는 중..."
    kill -INT -- -$p 2>/dev/null
    for i in $(seq 15); do kill -0 -- -$p 2>/dev/null || break; sleep 1; done
    kill -0 -- -$p 2>/dev/null && { kill -TERM -- -$p 2>/dev/null; sleep 2; kill -KILL -- -$p 2>/dev/null; }
    echo "⏹ $n 끔"
  done
  rm -f $P
  echo "📁 기록: $(readlink ~/robot_logs/mobile_latest)"
fi
# 남은 것 (터미널을 그냥 닫으면 ros2 launch 아래 노드가 남음 → 카메라가 켜진 채로)
PAT='ros2 launch|ros2 run|lib/mobile_robot|mobile_robot_arm/scripts|policy_executor|il_policy_node|hmi_node|twist_mux|usb_cam|raised_hand|component_container|nav2_|lifecycle_manager|ros2_control_node|spawner|robot_state_publisher|il_record_ros|il_run_ros|tray_teach|grip_teleop|lerobot-'
LEFT=$(pgrep -f "$PAT" | grep -v "^$$\$")
if [ -n "$LEFT" ]; then
  echo "🧹 남은 노드 $(echo "$LEFT" | wc -l)개 정리 (팔은 home 에서, 힘이 빠짐)"
  pkill -INT -f "$PAT"; sleep 5
  pkill -TERM -f "$PAT" 2>/dev/null; sleep 2
  pkill -KILL -f "$PAT" 2>/dev/null
fi
ros2 daemon stop >/dev/null 2>&1
R=$(pgrep -af "$PAT")
[ -z "$R" ] && echo "✅ 모바일 노드 전부 꺼짐" || { echo "⚠️ 아직 남음:"; echo "$R"; }
