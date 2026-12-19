#!/bin/bash
# mobile_down (12-19): mobile_up 으로 켠 것 끄기. 정책 → 실행기 → Nav2 → 도킹 → robot(팔·미션·link·화면) 순서.
# 팔은 home 에 둔 채 끌 것 (robot 이 꺼지면 팔 힘이 빠짐).
trap "" INT
P=~/.ros/mobile_up.pids
[ -f $P ] || { echo "켜진 것 없음"; exit 0; }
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
