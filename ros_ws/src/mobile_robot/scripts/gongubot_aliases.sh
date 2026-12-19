# 공구봇 모바일 로봇 별칭 모음 (12-19). 노트북 ~/.bashrc 에 이 한 줄만:
#   source ~/vicpinky_ws/src/vicpinky_voice/scripts/gongubot_aliases.sh
# ROS 환경(ROS_DOMAIN_ID=53, ROS_STATIC_PEERS, setup.bash)은 ~/.bashrc 에 그대로 둠 (이 파일보다 위에).
# 목록 보기: g_help      팔 별칭만: arm_help      정리 문서: docs/ALIASES.md

_G_SRC=~/vicpinky_ws/src/vicpinky_voice
_G_ENV='source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash'

# ── 1. 로봇 노드 켜기 ────────────────────────────────────────────────
# robot: 임무·팔·도킹 등 노트북 쪽 노드 전부 (인자 = launch 인자)
alias robot="$_G_ENV && ros2 run mobile_robot_tools robot"
# robot_arm: 바퀴 없이 팔만 (모방학습 칸 1,2,3 · 팔 속도 1.0)
alias robot_arm='robot dry_run:=true arm_teleop:=true policy_slots:=1,2,3 arm_speed:=1.0 hand_give:=false stt:=false follow:=false hmi:=false'
# gongubot: 예전 팀 연결 실행 (도킹+Nav2+말하기+link). 미션 노드가 없어 take_from_tray 는 못 받음 → 팀 시험은 sys_up
alias gongubot="bash $_G_SRC/scripts/team_up.sh"

# ── 2. 팀(메인 서버) 연동 시험 ───────────────────────────────────────
# 터미널 1 sys_up → 터미널 2 arm_exec → 터미널 3 arm_policy → 메인이 take_from_tray / confirm 을 보냄
alias sys_up='robot_arm link:=true'
# 메인과 주고받는 신호 보기 (보기만)
alias sys_watch="$_G_ENV && ros2 topic echo /mobile/task/event"
alias sys_state="$_G_ENV && ros2 topic echo /mobile/state"
# 메인 없이 메인 명령 대신 보내기: sys_take <공구> [넣을 칸]  /  sys_confirm
sys_take() { ros2 topic pub --once /mobile/task/command factory_interfaces/msg/TaskCommand \
  "{task_id: 't-$(date +%s)', job_id: 'TEST', module_id: 'mobile', type: 'take_from_tray', tool: '${1:-hammer}', slot: ${2:-1}}"; }
sys_confirm() { ros2 topic pub --once /mobile/task/command factory_interfaces/msg/TaskCommand \
  "{task_id: 't-$(date +%s)', job_id: 'TEST', module_id: 'mobile', type: 'confirm'}"; }

# ── 3. 주행 (nav_dbg, 기록은 nav_dbg 로그에 남음) ─────────────────────
# vic1 에서 먼저: ssh vic1 → bu   (vic1 ~/.bashrc: alias bu='ros2 launch vicpinky_bringup bringup.launch.xml', 도메인 53)
alias nup="bash $_G_SRC/nav_dbg/up.sh"        # nup b|a|c|v : 도킹+Nav2 켜기 (아래캠 이름으로 찾음)
alias ndown="bash $_G_SRC/nav_dbg/down.sh"    # 끄기
alias gar="bash $_G_SRC/nav_dbg/gar.sh"       # gar <자리> [true] : 한 자리로 (true = 도킹 건너뜀)
alias gseq="bash $_G_SRC/nav_dbg/gseq.sh"     # gseq <자리> <자리> ... : 차례로 돌기
ga() { ( cd ~/vicpinky_ws && source install/setup.bash && ros2 action send_goal /go_area \
  mobile_robot_interfaces/action/GoArea "{area: $1, skip_dock: ${2:-false}}" --feedback ); }   # go_area 직접 (로그 없음)
# 시작 자리 알려주기 (home 도킹 상태에서): echo "docked openarm" > ~/.ros/mobile_dock_state

# ── 4. 팔 (OMX 모방학습·트레이) ──────────────────────────────────────
source $_G_SRC/scripts/arm_aliases.sh

g_help() {
  cat <<'EOF'
[노드]   robot <인자> | robot_arm (팔만) | gongubot (예전 팀 실행)
[팀시험] 1 sys_up | 2 arm_exec | 3 arm_policy | sys_watch · sys_state (보기) | sys_take <공구> · sys_confirm (메인 대신)
[주행]   vic1: bu | nup c | gseq <자리>... | gar <자리> [true] | ga <자리> | ndown
[팔]     arm_help 로 따로 보기
EOF
}
