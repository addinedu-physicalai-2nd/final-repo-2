# mobile_robot_navigation — 팀 맵 + Nav2 (vic1, 도메인 53)

팀원이 vic2 로 만든 묶음(12-15, `vic2_nav_share`)을 vic1 에 맞춘 패키지. 원본 README 는 **도메인 60** — 우리는 **53** (50 서버·51 오픈암·52 조립·53 모바일).

| 파일 | 내용 |
|---|---|
| `maps/finalproject_map.pgm`·`.yaml` | 팀 맵 (353×348칸, 5 cm/칸). 손으로 정리한 맵 — 막아 둔 경계 일부는 실제 벽이 아님(라이다에 안 보임), SLAM 원본과 ~5 cm 다를 수 있음 |
| `scripts/make_nav2_safe.sh` | Nav2 를 켤 컴퓨터의 **원본** `nav2_params.yaml` → `~/maps/nav2_safe_vic1.yaml` (vic2 것을 복사하지 않음) |
| `scripts/start_nav.sh` | 도메인 53·설정 파일 확인 후 Nav2 실행 |
| `launch/navigation.launch.xml` | `vicpinky_navigation/bringup_launch.xml` 에 팀 맵·수정본 설정을 넣음 |

수정본에서 바뀌는 것 (모두 `controller_server`): 테두리 충돌 검사 `ObstacleFootprint`(0.02) 추가, 최고 속도 0.25 → 0.15 m/s, 도착 오차 0.25 → 0.10 m.
로봇 크기(60×70 cm)·inflation 은 그대로 — 문 폭 약 78 cm, 한쪽 여유 약 9 cm.
도착 오차 10 cm 는 도킹 시작점 오차로 충분 (12-15 실기: 시작점 옆 4~10 cm 어긋나도 천장 마커로 다시 잡음).

## 처음 한 번
```bash
echo $ROS_DOMAIN_ID                       # 53 이어야 함 (vic1 은 아직 52 일 수 있음 → ~/.bashrc 고치고 새 터미널)
ros2 run mobile_robot_navigation make_nav2_safe.sh   # "완료" 와 바뀐 줄 diff 가 나와야 함
```

## 실행
- 빅핑키: `ros2 launch vicpinky_bringup bringup.launch.xml`
- Nav2 (빈 터미널, SLAM·텔레옵 끈 상태): `ros2 run mobile_robot_navigation start_nav.sh`
- RViz: `ros2 launch vicpinky_navigation nav2_view.launch.xml` → 2D Pose Estimate → 라이다 점이 문틀과 겹치는지 → 비상정지 옆에 사람 두고 Nav2 Goal
- 확인: `ros2 param get /controller_server FollowPath.critics` 에 `ObstacleFootprint`

알려진 문제 (팀원 기록): bringup `Failed to set velocity mode` → Ctrl+C 후 다시. 문 앞 정렬 좌표 명령이 한 번 ABORTED (원인 모름).
구역 이름(`openarm_l`·`openarm_r`·대기(충전) 도킹 등)은 팀원이 정하면 맞춤.
