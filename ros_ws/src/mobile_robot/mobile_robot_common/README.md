# mobile_robot_common — 여러 패키지가 같이 쓰는 계산·로그

| 모듈 | 하는 일 | 쓰는 곳 |
|---|---|---|
| `geometry.py` | 라이다 점, 사람까지 거리(건넴 거리 D), 앞 통로 검사, 카메라 방향 | approach, mission, calibration |
| `scan_reader.py` | `/scan_filtered` 를 받아 base_link 점으로 (ROS) | mission, calibration |
| `handover.py` | 내민 손 고르기, 손 높이 → 팔 자세, 필터, 보정 파일(`~/give_grid.json`) 읽기 | mission, calibration |
| `diag.py` | 1초마다 숫자 같은 건 `~/robot_logs/YYYYMMDD/<이름>.log` 로만 | mission |

ROS 없이 테스트할 수 있게 계산만 둔다 (`scan_reader` 만 ROS 구독).
