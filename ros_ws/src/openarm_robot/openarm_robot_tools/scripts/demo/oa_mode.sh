#!/usr/bin/env bash
# 팔 컨트롤러(forward / JTC) 상태 보기 + 전환을 한 줄로.
#
#   oa_mode                    지금 상태 (팔마다 fwd / jtc)
#   oa_mode left jtc           왼팔을 JTC 로       (pose_tuner, save_pose reference, MoveIt)
#   oa_mode right fwd          오른팔을 forward 로  (Mini teleop, ACT, oa_go)
#   oa_mode both jtc           양팔 같이
#   oa_mode record             녹화·ACT 세팅: 왼팔 fwd + 오른팔 jtc (오른팔 자세 고정)
#   oa_mode tune right         pose_tuner 세팅: 그 팔 jtc
#
# JTC 로 바꾸면 그 순간 자세를 그대로 잡고 있음. forward 로 바꾸기 전에는 Mini / safety_filter 를 끌 것
# (켜 둔 채 바꾸면 예전 명령을 붙잡고 있어서 팔이 튐).

set -u

fwd() { echo "$1_forward_position_controller"; }
jtc() { echo "$1_joint_trajectory_controller"; }

lc() { ros2 control list_controllers 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g'; }  # 색 코드 제거

state_of() {  # 컨트롤러 이름 → active / inactive / unconfigured / (없음)
  lc | awk -v n="$1" '$1==n {print $NF}' | head -1
}

show() {
  local out
  out=$(lc)
  [[ -n "$out" ]] || { echo "controller_manager 없음 (bringup 켜져 있는지 확인)"; return 1; }
  for arm in left right; do
    local f j m
    f=$(awk -v n="$(fwd $arm)" '$1==n {print $NF}' <<<"$out")
    j=$(awk -v n="$(jtc $arm)" '$1==n {print $NF}' <<<"$out")
    if [[ "$f" == active* ]]; then m="fwd"; elif [[ "$j" == active* ]]; then m="jtc"; else m="없음(둘 다 꺼짐)"; fi
    printf '  %-5s : %-4s   (forward=%s, jtc=%s)\n' "$arm" "$m" "${f:-없음}" "${j:-없음}"
  done
  if ros2 node list 2>/dev/null | grep -qi safety; then
    echo "  safety_filter 켜져 있음 (forward 팔에 명령을 보내는 중)"
  fi
}

switch() {  # switch <left|right> <jtc|fwd>
  local arm=$1 mode=$2 on off
  if [[ $mode == jtc ]]; then on=$(jtc "$arm"); off=$(fwd "$arm"); else on=$(fwd "$arm"); off=$(jtc "$arm"); fi
  local s_on s_off
  s_on=$(state_of "$on"); s_off=$(state_of "$off")
  if [[ "$s_on" == active* ]]; then echo "  $arm: 이미 $mode"; return 0; fi
  if [[ $mode == fwd ]] && ros2 node list 2>/dev/null | grep -qi safety; then
    echo "  경고: safety_filter 가 켜져 있음. forward 로 바꾼 뒤 safety_filter 를 재시작해야 팔이 안 튐"
  fi
  if [[ -z "$s_on" ]]; then
    ros2 control load_controller --set-state inactive "$on" >/dev/null 2>&1 || { echo "  $on load 실패"; return 1; }
  elif [[ "$s_on" == unconfigured* ]]; then
    ros2 control set_controller_state "$on" inactive >/dev/null 2>&1
  fi
  local args=(--activate "$on")
  [[ "$s_off" == active* ]] && args+=(--deactivate "$off")
  if ros2 control switch_controllers "${args[@]}" --strict >/dev/null 2>&1; then
    echo "  $arm: $([[ $mode == jtc ]] && echo fwd || echo jtc) → $mode"
  else
    echo "  $arm: 전환 실패 ($off → $on). ros2 control list_controllers 로 확인"
    return 1
  fi
}

norm_mode() { case "$1" in jtc|traj|j) echo jtc ;; fwd|forward|f) echo fwd ;; *) echo "" ;; esac; }

case "${1:-}" in
  "" | status) show ;;
  record | act)
    switch right jtc; switch left fwd; show ;;
  tune)
    arm=${2:-right}; switch "$arm" jtc; show ;;
  left | right | both)
    mode=$(norm_mode "${2:-}")
    [[ -z $mode ]] && { echo "사용: oa_mode $1 jtc|fwd"; exit 1; }
    if [[ $1 == both ]]; then switch left "$mode"; switch right "$mode"; else switch "$1" "$mode"; fi
    show ;;
  -h | --help | help) sed -n '2,14p' "$0" ;;
  *) echo "모르는 명령: $1  (oa_mode help)"; exit 1 ;;
esac
