# mobile_robot_calibration — 보정·측정 도구

로봇 동작에는 필요 없고, 환경이 바뀌었을 때나 값을 잴 때만 쓴다. 모두 `robot` 이 켜진 상태에서 **빈 터미널**에서 실행.
팔 연결은 저절로 고름: 팔 노드(ros2_control, 기본)가 있으면 그것, 없으면 예전 팔 서버 (`mobile_robot_arm/arm_link.py`). 켤 때 `팔 연결: …` 으로 나옴.

| 명령 | 하는 일 | 결과 |
|---|---|---|
| `ros2 run mobile_robot_calibration give_setup` | 팔 높이 위·아래 한계 (키보드 w/x 꾹, Enter). **예전 팔 서버에서만** (`robot arm_backend:=lerobot`, 그 전에 `pan_front.py --undo`) | `~/tray_seq.json` |
| `ros2 run mobile_robot_calibration give_sweep` | 손 높이 ↔ 팔 자세 매핑 + 건넴 거리 D (정면, 음성 안내, 키보드 없음) | `~/give_grid.json` |
| `ros2 run mobile_robot_calibration reach_measure` | 건넴 자리에서 몸이 화면에 보이는지·흔들림 측정 | `~/handover_logs/` |
| `ros2 run mobile_robot_calibration pull_probe` | 당김 감지용 위치·전류 기록 | `~/handover_logs/` |

자세한 절차: [`mobile_robot_mission/README.md`](../mobile_robot_mission/README.md) '손 따라 건네기' 준비.
