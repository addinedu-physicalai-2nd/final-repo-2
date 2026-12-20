# 모바일 로봇 명령 (12-19, 영상·발표용 최소). 노트북 ~/.bashrc 에 한 줄 (ROS 환경 줄 아래):
#   source ~/vicpinky_ws/src/vicpinky_voice/scripts/mobile_aliases.sh
# vic1(빅핑키)에서는:  bu   (라이다·바퀴. 주차 시험이면 안 켜도 됨)
# 개발용(팔 가르치기·녹화·주행 디버그)은:  source ~/vicpinky_ws/src/vicpinky_voice/scripts/dev_aliases.sh

# 메인 서버(5090) 주소: 현장 화면 '상판' 칸을 메인 장부에서 읽음. 모르면 비워 두기 (칸 = 모름)
export MAIN_URL="${MAIN_URL:-http://192.168.0.4:8090}"   # 5090 (12-19 hostname -I)

# vic1 주소는 랜선·와이파이에 따라 바뀜 (12-19 .185 → .7) → 터미널을 열 때마다 vic1.local 로 찾아 ROS_STATIC_PEERS 를 맞춤 (2초 안에 못 찾으면 ~/.bashrc 값 그대로)
_V1=$(timeout 2 getent ahostsv4 vic1.local 2>/dev/null | awk '$1 ~ /^192\.168\.0\./ {print $1; exit}')
[ -n "$_V1" ] && export ROS_STATIC_PEERS="$_V1;192.168.0.4"   # vic1 · 5090

_MOB=~/vicpinky_ws/src/vicpinky_voice/scripts
alias mobile_check="bash $_MOB/mobile_check.sh"     # USB 4개 · vic1 · 메인 · (켜져 있으면) 노드 확인 — 읽기만
alias mobile_up="bash $_MOB/mobile_up.sh"           # 전부 켜기 (팔·미션·메인 연결·화면·도킹·Nav2·정책). Ctrl+C = 끄기
# 도킹 안 한 자리(원점 등)에서 새로 시작: 남은 노드 끄기 → '도킹 안 함' 표시 → 점검 → 켜기 (기본 RViz 켬, 인자 주면 그대로)
mobile_start() { bash $_MOB/mobile_down.sh && echo "undocked" > ~/.ros/mobile_dock_state && bash $_MOB/mobile_check.sh && bash $_MOB/mobile_up.sh "${@:-rviz}"; }
alias mobile_down="bash $_MOB/mobile_down.sh"       # 다른 터미널에서 끄기 (팔은 home 에서)
alias mobile_watch="python3 $_MOB/mobile_watch.py"  # 메인 ↔ 모바일 신호를 사람 말로 (보기만)
alias mobile_gui='pgrep -f hmi_node >/dev/null && echo "화면 이미 켜짐 → http://localhost:8090" || ros2 run mobile_robot_hmi hmi_node'   # 현장 화면만 (mobile_up 이 이미 켬)
mobile_home() {   # 비상 정리: 멈춤 잠금 풀고 하던 임무 정리 → 공구 제자리 → 팔 home
  ros2 topic pub --once -w 0 --qos-durability transient_local /robot/stop_lock std_msgs/msg/Bool '{data: false}' >/dev/null
  ros2 topic pub --once /mission/request std_msgs/msg/String '{data: "{\"cmd\":\"home\"}"}'
}
mobile_stop() {   # 비상 멈춤: 바퀴 잠금 + 팔·임무 그 자리에 (풀기 = mobile_home 또는 메인의 다음 명령)
  ros2 topic pub --once -w 0 --qos-durability transient_local /robot/stop_lock std_msgs/msg/Bool '{data: true}' >/dev/null
  ros2 service call /arm/stop std_srvs/srv/Trigger >/dev/null
  ros2 topic pub --once /mission/request std_msgs/msg/String '{data: "{\"cmd\":\"cancel\"}"}'
}

mobile_help() {
  cat <<'H'
[vic1]  bu                      라이다·바퀴 (주차 시험이면 안 켬)
[노트북] mobile_check            USB·vic1·메인·노드 확인 (읽기만)
        mobile_start            원점 등에서 새로 시작 (끄기→점검→켜기, RViz 포함)
        mobile_up               전부 켜기 · Ctrl+C 끄기   (mobile_down = 다른 터미널에서 끄기)
        mobile_watch            메인 ↔ 모바일 신호 보기
        mobile_gui              현장 화면 http://localhost:8090 (mobile_up 이 이미 켬)
[비상]  mobile_stop             바퀴 잠금 + 팔·임무 멈춤
        mobile_home             멈춘 것 정리 → 팔 home
H
}
