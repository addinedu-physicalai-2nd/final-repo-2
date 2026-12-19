#!/usr/bin/env bash
# LeRobot 설정(lerobot.yaml)을 팔별 프로필로 바꿔 끼우기.
# 교안 record / policy 는 설정 파일 하나(arm, cameras)만 읽어서, 왼팔 집기와 오른팔 집기·걸기를 오갈 때마다 바꿔야 한다.
#
#   oa_lr                          지금 설정 (팔, 카메라, 장치가 있는지)
#   oa_lr left | right             그 팔 프로필로 전환 (src 와 install/share 둘 다 씀 → 빌드 필요 없음)
#   oa_lr use right_hang           이름으로 아무 프로필이나 (lerobot_profiles/<이름>.yaml)
#   oa_lr set right wrist <장치>    프로필의 카메라 장치 바꾸기 (예: /dev/video4 또는 /dev/v4l/by-path/...)
#   oa_lr set right -wrist         프로필에서 그 카메라 빼기
#   oa_lr cams                     연결된 카메라 목록 (by-path 는 USB 포트 기준이라 다시 꽂아도 같은 이름)
#   oa_lr ds take_hammer           데이터셋이 어느 팔·카메라로 녹화됐는지
#
# 프로필: ~/dev_ws/edu_openarm/lerobot_profiles/{left,right}.yaml
# 처음 실행 때 지금 설정을 그 팔 프로필 + original.yaml(되돌리기용) 으로 저장한다.
# 주의: 같은 데이터셋은 카메라 이름이 같아야 이어서 녹화된다. 정책을 돌릴 때도 학습 때와 같은 팔·카메라 이름이어야 함.

set -u
WS=~/dev_ws/edu_openarm
SRC=$WS/src/openarm_lerobot/config/lerobot.yaml
PROF=$WS/lerobot_profiles
PY=/usr/bin/python3

share() {
  local p
  p=$(ros2 pkg prefix openarm_lerobot 2>/dev/null) || { echo ""; return; }
  echo "$p/share/openarm_lerobot/config/lerobot.yaml"
}

init() {
  [[ -d $PROF ]] && return
  mkdir -p "$PROF"
  local cur
  cur=$(share); [[ -f $cur ]] || cur=$SRC
  cp "$cur" "$PROF/original.yaml"
  local arm
  arm=$($PY -c "import yaml,sys;print(yaml.safe_load(open(sys.argv[1]))['arm'])" "$cur")
  cp "$cur" "$PROF/$arm.yaml"
  echo "프로필 처음 만듦: 지금 설정을 $PROF/$arm.yaml, 원본을 original.yaml 로 저장"
}

show() {  # $1 = yaml 파일
  $PY - "$1" <<'EOF'
import os, sys, yaml
c = yaml.safe_load(open(sys.argv[1]))
print(f"  arm: {c['arm']}   fps {c['fps']}   {c['image_width']}x{c['image_height']}")
for k, v in (c.get('cameras') or {}).items():
    ok = '있음' if os.path.exists(str(v)) else '없음 !!'
    real = os.path.realpath(str(v)) if os.path.exists(str(v)) else ''
    print(f"  camera {k:6s} {v}  ({ok}{' → ' + real if real and real != str(v) else ''})")
EOF
}

case "${1:-}" in
  "")
    init
    s=$(share)
    echo "지금 설정 ($s$( [[ -L $s ]] && echo ', symlink'))"
    show "${s:-$SRC}"
    for a in left right; do [[ -f $PROF/$a.yaml ]] && { echo "프로필 $a:"; show "$PROF/$a.yaml"; }; done
    ;;
  left|right)
    init
    if [[ ! -f $PROF/$1.yaml ]]; then
      other=$([[ $1 == left ]] && echo right || echo left)
      $PY - "$PROF/$other.yaml" "$PROF/$1.yaml" "$1" <<'EOF'
import sys, yaml
c = yaml.safe_load(open(sys.argv[1])); c['arm'] = sys.argv[3]
yaml.safe_dump(c, open(sys.argv[2], 'w'), sort_keys=False, allow_unicode=True)
EOF
      echo "$1 프로필이 없어서 $other 프로필에서 arm 만 바꿔 만듦 → 손목 캠은 'oa_lr set $1 wrist <장치>' 로 바꿀 것"
    fi
    s=$(share)
    cp "$PROF/$1.yaml" "$SRC"
    [[ -n $s && ! $s -ef $SRC ]] && cp "$PROF/$1.yaml" "$s"
    echo "LeRobot 설정 → $1"
    show "$SRC"
    ;;
  use)
    # 아무 프로필이나 (예: right_hang = 걸기용 top HCAM). hang_demo 가 단계마다 부름
    init
    [[ -f $PROF/${2:-}.yaml ]] || { echo "$PROF/${2:-}.yaml 없음"; exit 1; }
    s=$(share)
    cp "$PROF/$2.yaml" "$SRC"
    [[ -n $s && ! $s -ef $SRC ]] && cp "$PROF/$2.yaml" "$s"
    echo "LeRobot 설정 → 프로필 $2"
    show "$SRC"
    ;;
  set)
    init
    [[ $# -ge 3 ]] || { echo "사용: oa_lr set <left|right> <카메라이름> <장치>  또는  oa_lr set <arm> -<카메라이름>"; exit 1; }
    f=$PROF/$2.yaml
    [[ -f $f ]] || { echo "$f 없음 → 먼저 'oa_lr $2'"; exit 1; }
    $PY - "$f" "$3" "${4:-}" <<'EOF'
import sys, yaml
f, name, dev = sys.argv[1:4]
c = yaml.safe_load(open(f))
if name.startswith('-'):
    c['cameras'].pop(name[1:], None)
else:
    c['cameras'][name] = dev
yaml.safe_dump(c, open(f, 'w'), sort_keys=False, allow_unicode=True)
EOF
    echo "$2 프로필:"; show "$f"
    cur=$($PY -c "import yaml,sys;print(yaml.safe_load(open(sys.argv[1]))['arm'])" "$SRC")
    [[ $cur == "$2" ]] && { echo "(지금 쓰는 팔이라 바로 적용)"; bash "$0" "$2" >/dev/null; }
    ;;
  cams)
    v4l2-ctl --list-devices 2>/dev/null
    echo "--- by-path (USB 포트 기준, 다시 꽂아도 같음) ---"
    ls -l /dev/v4l/by-path/ 2>/dev/null | awk '/index0/ {print $9, $10, $11}'
    ;;
  ds)
    r=~/.cache/huggingface/lerobot/local/${2:?데이터셋 이름}
    [[ -f $r/meta/info.json ]] || r=$2
    $PY - "$r/meta/info.json" <<'EOF'
import json, sys
f = json.load(open(sys.argv[1]))['features']
st = f.get('observation.state', {}).get('names') or []
print('  팔:', 'right' if any('right' in str(n) for n in st) else 'left' if st else '?')
print('  카메라:', [k.split('.')[-1] for k in f if k.startswith('observation.images.')])
EOF
    ;;
  *)
    sed -n 2,13p "$0"
    ;;
esac
