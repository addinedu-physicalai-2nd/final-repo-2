# 12-17 저녁 인계 (go_area 루트 실기)

## 된 것
- `/go_area` 액션으로 움직이는 것은 됨. 명령 `ga <자리> [true]` (true = 도킹 없이 길만). `~/.bashrc`에 함수로 넣음.
- 출발 = 지금 자리(TF)에서 가장 가까운 저장 자리 (`from_radius` 100). 정해 둔 길(`areas.yaml` routes)이 있으면 경로 계획 없이 그 순서로 감.
- 실기: `ga workspace true` 성공, 2D Pose Estimate 뒤 `ga openarm` 성공.

## 안 된 것 (원인: Nav2 파라미터 + door 좌표)
- 작업장 → 조립대(`ga assembly`): Nav2가 못 감 (문 근처에서 막힘).
- home → 조립대(`ga assembly`): Nav2가 못 감.
- 경유점에서 빙글빙글 도는 문제가 있었음 → `pass_radius` 0.3 → 0.7.

## 지금 상태 (노트북 파일, 아직 커밋 안 함)
- `nav2_params_vic1.yaml` = 제조사 기본값 그대로.
- `areas.yaml`: door2·door3 뺌, door1 {x -2.080, y -0.110}만 남음. routes는 문 1개 또는 빈 목록.
- `go_area_server.cpp`: TF 출발 판단, 정해 둔 길이면 ComputePath 안 함, pass_radius 0.7.
- `test_go_area.cpp`는 아직 door2·door3가 있다고 봄 → 고쳐야 함.
- 상태 파일이 `unknown`이면 출발 거절 → 칸 밖 확인 뒤 `echo undocked > ~/.ros/mobile_dock_state`.

## 다음 할 것
1. Nav2가 문을 지나가도록 고치기 (footprint·inflation·critic 등 파라미터, 문 좌표를 문 한가운데로 둘지).
2. 5개 루트 실기: 작업장→오픈암, 작업장→조립대, 조립대→작업장, home→조립대, home→작업장.
3. gtest 고치기 → 커밋 → 팀 저장소 동기화. ENGINEERING_LOG D150 기록.
