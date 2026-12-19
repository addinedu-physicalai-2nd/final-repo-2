# mobile_robot_hmi — 모바일 로봇 현장 화면 (12-17 밤)

조립 셀 `assembly_robot_link` 현장 화면, `main_service` 관제 화면과 **같은 틀** (C++ httplib 가 `web/index.html` 을 띄움, 같은 팔레트·글꼴·멈춰 버튼).
우리 모듈이 하는 일(자리 이동·도킹, 공구 가져오기·넣기·반납, 팔·사람)을 보여 주고 명령을 보냄.

```
http://<노트북>:8090
```

## 화면 (12-19: 같은 크기 상자 4개, 2×2)
| 칸 | 내용 | 어디서 |
|---|---|---|
| 위 줄 | link · Nav2 · 도킹 · 팔 · 위치 상태, 받은 시각, **멈춰** (지금 작업 취소, 비상정지 아님) | `/mobile/state`, go_area 서버, `~/.ros/mobile_dock_state`, `/arm/state`, TF |
| 지금 하는 일 (왼쪽 위) | 작업 이름·단계 (위→아래), 걸린 시간, 성공·실패. 끝난 작업은 늦게 온 '받음' 에 되돌아가지 않음 | `/mobile/task/event`, `/mobile/task/command` |
| 위치 (오른쪽 위) | 단순화한 평면도 + 로봇 | areas.yaml, TF map→base_footprint |
| 로그 (왼쪽 아래) | 작업 시작·끝(사람 말로, 작업 id·아이콘 없음), 로봇이 한 말, 경고·오류만 | `/mobile/task/event`, `/robot/say`, `/robot/event` 의 ⚠️·❌ |
| 상판 (오른쪽 아래) | 위에서 본 상판: 받침 트레이(있음 / 팔이 들고 있음), 1번 칸(가운데)·2번 칸(바깥, 오픈암 쪽)의 공구 | 트레이 = `/arm/state`, 칸 = **main_service 장부** (`GET <main_url>/api/state` 의 `slots`, 1초마다) |

상판 칸은 메인 장부를 그대로 씀 (메인 DB·관제 화면과 같은 값). 메인 주소: 파라미터 `main_url` 또는 환경변수 `MAIN_URL` (예 `http://<5090>:8090`). 없거나 연결이 안 되면 칸은 '모름'.

## 명령은 팀 서버와 같은 길
화면 → `POST /api/command {"type":…}` → `hmi_core.command()` 가 값 확인 → **`/mobile/task/command` (TaskCommand, job_id "HMI", task_id "hmi-시각-번호")**
→ `mobile_robot_link` 가 실행·거절. 그래서 서버로 와도, 말로 와도, 화면으로 와도 똑같이 움직이고 같은 규칙 (하는 중이면 REJECTED,
팔이 제자리가 아니면 go_area REJECTED). 화면이 바퀴·팔을 따로 움직이는 길은 없음. **link 가 꺼져 있으면 명령이 안 감** (알람으로 보임).

## 켜기
- `robot.launch.xml` 이 같이 켬 (`hmi:=true` 기본, 명령은 `link:=true` 일 때 감). 따로: 별칭 `mobile_gui`.
- 혼자: `ros2 run mobile_robot_hmi hmi_node` (파라미터 `port` 8090, `map_file`, `areas_file`, `camera_topic`, `base_frame` base_footprint)
- 화면만 고칠 때 (ROS·로봇 없이): `python3 tools/mock_server.py --scene moving|door|error|idle|take|done` → http://localhost:8090 (진짜 지도·자리 + 가짜 상태)

## 구조 (팀 규칙: 판단 C++ 라이브러리 + 얇은 노드 + gtest)
- `hmi_core` (ROS 없음): 상태 모으기 → `/api/state` JSON, 화면 명령 확인 → TaskCommand 값. `test/test_hmi_core.cpp`
- `hmi_node`: 구독·TF·파일 → core, httplib 서버 (`/`, `/api/state`, `/api/map`, `/map.pgm`, `/stream.mjpg`, `/api/command`)
- `web/index.html`: 화면 하나 (지도는 PGM 을 canvas 로 그림)
- `include/third_party/httplib.h`: 팀 저장소 assembly_robot_link 와 같은 판 (0.18.3, MIT)
