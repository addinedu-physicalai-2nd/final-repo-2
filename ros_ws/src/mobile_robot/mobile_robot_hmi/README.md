# mobile_robot_hmi — 모바일 로봇 현장 화면 (12-17 밤)

조립 셀 `assembly_robot_link` 현장 화면, `main_service` 관제 화면과 **같은 틀** (C++ httplib 가 `web/index.html` 을 띄움, 같은 팔레트·글꼴·멈춰 버튼).
우리 모듈이 하는 일(자리 이동·도킹, 공구 가져오기·넣기·반납, 팔·사람)을 보여 주고 명령을 보냄.

```
http://<노트북>:8090
```

## 화면
| 칸 | 내용 | 어디서 |
|---|---|---|
| 위 줄 | link · Nav2 · 도킹 · 팔 · 위치 상태, 받은 시각, **멈춰** (지금 작업 취소 = 말로 "멈춰", 비상정지 아님) | `/mobile/state`, go_area 서버, `~/.ros/mobile_dock_state`, `/arm/state`, TF |
| 알람 | link 꺼짐 · 모바일 오류·멈춤 · 도킹 상태 모름 · 팔 오류·연결 안 됨 · go_area 서버 없음 | 위와 같음 |
| 지도 | 맵 + 자리(▲ 방향)·경유점·정해 둔 길(점선)·문 통과(teal)·몸 사각형(축 앞 0.12·뒤 0.52 m) | `mobile_robot_navigation` 의 map yaml·areas.yaml, TF map→base_footprint |
| 손 카메라 | `/camera/image_raw/compressed` (jpeg 그대로 MJPEG) | docking.launch |
| 지금 일 | 모듈 상태·작업 id, 자리 이동 단계 (빠지기·경로·이동·도착·도킹), 서버 메시지, 임무·팔·따라가기·도킹 | `/mobile/state`, `/mobile/task/event`, `/mission/state` … |
| 명령 | 이동 (작업장·조립대·오픈암, 도킹까지), 공구 (가져와·반납 1→2·칸에 넣기), 팔·사람 (제자리·받쳐줘·됐어·이리 와) | → `/mobile/task/command` |
| 로그 | 화면 명령, 작업 이벤트, 로봇이 한 말(`/robot/say`), `/robot/event` | |

## 명령은 팀 서버와 같은 길
화면 → `POST /api/command {"type":…}` → `hmi_core.command()` 가 값 확인 → **`/mobile/task/command` (TaskCommand, job_id "HMI", task_id "hmi-시각-번호")**
→ `mobile_robot_link` 가 실행·거절. 그래서 서버로 와도, 말로 와도, 화면으로 와도 똑같이 움직이고 같은 규칙 (하는 중이면 REJECTED,
팔이 제자리가 아니면 go_area REJECTED). 화면이 바퀴·팔을 따로 움직이는 길은 없음. **link 가 꺼져 있으면 명령이 안 감** (알람으로 보임).

## 켜기
- `robot.launch.xml` 이 같이 켬 (`hmi:=true` 기본, 명령은 `link:=true` 일 때 감). `team.launch.xml` 도 켬.
- 혼자: `ros2 run mobile_robot_hmi hmi_node` (파라미터 `port` 8090, `map_file`, `areas_file`, `camera_topic`, `base_frame` base_footprint)
- 화면만 고칠 때 (ROS·로봇 없이): `python3 tools/mock_server.py --scene moving|door|error|idle` → http://localhost:8090 (진짜 지도·자리 + 가짜 상태)

## 구조 (팀 규칙: 판단 C++ 라이브러리 + 얇은 노드 + gtest)
- `hmi_core` (ROS 없음): 상태 모으기 → `/api/state` JSON, 화면 명령 확인 → TaskCommand 값. `test/test_hmi_core.cpp`
- `hmi_node`: 구독·TF·파일 → core, httplib 서버 (`/`, `/api/state`, `/api/map`, `/map.pgm`, `/stream.mjpg`, `/api/command`)
- `web/index.html`: 화면 하나 (지도는 PGM 을 canvas 로 그림)
- `include/third_party/httplib.h`: 팀 저장소 assembly_robot_link 와 같은 판 (0.18.3, MIT)
