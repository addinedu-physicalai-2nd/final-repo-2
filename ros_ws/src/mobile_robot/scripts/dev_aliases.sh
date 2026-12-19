# 개발용 명령 (12-19). 평소엔 안 불러옴 — 필요할 때만:  source ~/vicpinky_ws/src/vicpinky_voice/scripts/dev_aliases.sh
# 평소 명령은 mobile_aliases.sh (mobile_help)
_DEV=~/vicpinky_ws/src/vicpinky_voice
source $_DEV/scripts/mobile_aliases.sh

# ── 노드 따로 켜기 ──
alias robot="source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash && ros2 run mobile_robot_tools robot"   # robot <launch 인자>
alias robot_arm='robot dry_run:=true arm_teleop:=true policy_slots:=1,2,3 hand_give:=false follow:=false hmi:=false link:=true'   # 바퀴 없이 팔·미션·메인 연결만

# ── 메인 없이 메인 명령 대신 보내기 ──
sys_take()    { ros2 topic pub --once /mobile/task/command factory_interfaces/msg/TaskCommand \
  "{task_id: 't-$(date +%s)', job_id: 'TEST', module_id: 'mobile', type: 'take_from_tray', tool: '${1:-hammer}', slot: ${2:-1}}"; }   # sys_take <공구> [칸]
sys_confirm() { ros2 topic pub --once /mobile/task/command factory_interfaces/msg/TaskCommand \
  "{task_id: 't-$(date +%s)', job_id: 'TEST', module_id: 'mobile', type: 'confirm'}"; }

# ── 주행 디버그 (nav_dbg, 노트북에만 있음). mobile_up 과 같이 켜지 말 것 (둘 다 도킹·Nav2) ──
alias nup="bash $_DEV/nav_dbg/up.sh"          # nup b|a|c|v : 도킹+Nav2+화면
alias ndown="bash $_DEV/nav_dbg/down.sh"
alias gar="bash $_DEV/nav_dbg/gar.sh"         # gar <자리> [true] : 한 자리로 (true = 도킹 건너뜀)
alias gseq="bash $_DEV/nav_dbg/gseq.sh"       # gseq <자리> <자리> ... : 차례로 (기록 nav_dbg/)
ga() { ros2 action send_goal /go_area mobile_robot_interfaces/action/GoArea "{area: $1, skip_dock: ${2:-false}}" --feedback; }

# ── 팔 (가르치기·녹화·모방학습) ──
source $_DEV/scripts/arm_aliases.sh            # arm_help
