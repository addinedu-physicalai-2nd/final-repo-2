#!/bin/bash
# vic1(또는 Nav2 를 켤 컴퓨터)에서 실행: 그 컴퓨터의 원본 nav2_params.yaml을 읽어 수정본 ~/maps/nav2_safe_vic1.yaml을 만듭니다. 원본은 바꾸지 않습니다.
# 팀원(vic2, 12-15) 스크립트 그대로 + 저장 이름만 nav2_safe_vic1.yaml. vic2 파일을 복사해 오지 말고 그 컴퓨터 원본에서 만들 것
# 사용법: bash make_nav2_safe.sh [원본 파일] [저장할 파일]
P=${1:-$HOME/vicpinky_ws/install/vicpinky_navigation/share/vicpinky_navigation/params/nav2_params.yaml}
O=${2:-$HOME/maps/nav2_safe_vic1.yaml}
[ -f "$P" ] || { echo "원본이 없습니다: $P"; exit 1; }
[ -e "$O" ] && { echo "이미 있습니다: $O (다시 만들려면 이름을 바꾸거나 옮긴 뒤 실행하세요)"; exit 1; }
grep -q "ObstacleFootprint" "$P" && { echo "원본에 이미 ObstacleFootprint가 있습니다. 중복 적용하지 않습니다."; exit 1; }
mkdir -p "$(dirname "$O")"
sed -E \
  -e '/critics:/s/"BaseObstacle"/"BaseObstacle", "ObstacleFootprint"/' \
  -e 's/^( *)BaseObstacle\.scale:.*/&\n\1ObstacleFootprint.scale: 0.02/' \
  -e 's/^( *)(max_vel_x|max_speed_xy): .*/\1\2: 0.15/' \
  -e 's/xy_goal_tolerance: 0\.25/xy_goal_tolerance: 0.10/' "$P" > "$O"
if grep -q 'critics:.*"ObstacleFootprint"' "$O" && grep -q 'ObstacleFootprint.scale: 0.02' "$O" \
   && grep -q 'max_vel_x: 0.15' "$O" && grep -q 'max_speed_xy: 0.15' "$O" && grep -q '^ *xy_goal_tolerance: 0.10' "$O"; then
  echo "완료: $O"; diff "$P" "$O"; exit 0
fi
echo "원본 형식이 예상과 달라 일부가 적용되지 않았습니다. 사용하지 마세요: $O"; exit 1
