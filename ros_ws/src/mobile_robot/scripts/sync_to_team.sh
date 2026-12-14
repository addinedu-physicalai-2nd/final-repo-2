#!/usr/bin/env bash
# 내 저장소(지금 브랜치의 커밋된 것) → 팀 저장소 ros_ws/src/mobile_robot/ 로 통째 복사해 커밋 (12-14).
# 개발·시험은 내 저장소에서, 정리된 시점마다 이걸로 팀 브랜치(feat/mobile-robot)에 올림. 푸시는 확인 뒤 직접.
#   scripts/sync_to_team.sh ~/team/final-repo-2
set -euo pipefail
TEAM="${1:?팀 저장소 경로 (예: ~/team/final-repo-2)}"
SRC="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$TEAM/ros_ws/src/mobile_robot"
if [ -n "$(git -C "$SRC" status --porcelain --untracked-files=no)" ]; then
  echo "⚠️ 내 저장소에 커밋 안 한 변경이 있음 → 먼저 커밋 (팀에는 커밋된 것만 올림)"; exit 1
fi
BR="$(git -C "$TEAM" rev-parse --abbrev-ref HEAD)"
if [ "$BR" != "feat/mobile-robot" ]; then
  echo "⚠️ 팀 저장소 브랜치가 $BR → git -C $TEAM checkout feat/mobile-robot"; exit 1
fi
REV="$(git -C "$SRC" rev-parse --short HEAD)"
rm -rf "$DEST" && mkdir -p "$DEST"
git -C "$SRC" archive HEAD | tar -x -C "$DEST"
git -C "$TEAM" add -A ros_ws/src/mobile_robot
if git -C "$TEAM" diff --cached --quiet; then
  echo "✅ 바뀐 것 없음 ($REV)"; exit 0
fi
git -C "$TEAM" diff --cached --stat | tail -3
git -C "$TEAM" -c user.name=JunYeoby -c user.email=leeswallow7277@icloud.com commit -qm "mobile_robot: 내 저장소 $REV 반영 (JunYeoby/gongubot_mobile_robot)"
echo "✅ 커밋함 ($REV). 확인 뒤: git -C $TEAM push -u origin feat/mobile-robot"
