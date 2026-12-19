# mobile_robot_perception

손 든 사람 인식. 로봇 위 노트북에서 실행합니다 (영상은 노트북에서 바로 판단, 결과만 토픽으로).

## 판단 방식
1. YOLO-pose로 사람마다 어깨·손목 위치를 찾고, ByteTrack으로 ID를 붙여 추적
2. 점수 s = (어깨 높이 − 손목 높이) ÷ 어깨 너비. 양팔 중 큰 값
   - s > 0.3 (얼굴 옆까지 가볍게 든 정도)이면 그 프레임은 "손 듦"
   - 기준을 일부러 낮게 잡음. 실제로는 음성 명령 뒤 몇 초 안에서만 대상을 고르므로,
     머리 긁기가 가끔 걸리는 것보다 자연스럽게 든 손을 놓치는 게 더 문제"
3. 최근 1초 동안 70% 이상 "손 듦"이면 확정 (순간 동작 무시)
4. 처음 확정된 사람을 대상(TARGET)으로 잡고, 화면에서 사라질 때까지 유지
5. 방향(도) = 몸통 중심(어깨·골반 평균)의 화면 가로 위치 + 카메라 화각. 왼쪽 +, 오른쪽 −
   - 박스 중심 대신 몸통을 쓰는 이유: 든 팔 때문에 박스가 한쪽으로 늘어나기 때문
   - 거리는 카메라로 재지 않고, 로봇에 올린 뒤 라이다에서 같은 방향 값을 읽음

## 단독 테스트 (ROS 없이)
```bash
ros2 run mobile_robot_perception hand_raise_demo --cam 0
ros2 run mobile_robot_perception hand_raise_demo --cam 0 --threshold 0.6   # 더 높이 들어야 인식
ros2 run mobile_robot_perception hand_raise_demo --cam 0 --model yolo11s-pose.pt   # 더 정확, 조금 느림
```
키: `q` 종료, `r` 대상 초기화

## ROS 2 노드
```
usb_cam ──/camera/image_raw──▶ raised_hand_node ──/person/target──▶ (따라가기 노드, 나중에)
                                      └──/person/debug_image/compressed (확인·관제용, 5 Hz)
```
```bash
sudo apt install -y ros-jazzy-usb-cam ros-jazzy-rqt-image-view
ros2 launch mobile_robot_perception raised_hand.launch.xml
ros2 topic echo /person/target                  # 다른 터미널
ros2 run rqt_image_view rqt_image_view /person/debug_image/compressed
```

음성 명령과 연결할 때는 `select_window:=8.0`으로 실행하고, 음성 노드가 `/person/select`를 부른 뒤 8초 안에 손 든 사람만 대상으로 잡습니다.
```bash
ros2 service call /person/select std_srvs/srv/Trigger    # 음성 명령 흉내
ros2 service call /person/reset std_srvs/srv/Trigger     # 대상 해제
```

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| threshold | 0.3 | 손 든 것으로 볼 점수 |
| hfov_deg | 70.0 | 카메라 수평 화각 (방향 계산용) |
| select_window | 0.0 | /person/select 뒤 대상을 고르는 시간(초). 0이면 항상 |
| window / ratio | 1.0 / 0.7 | 최근 window초 중 ratio 이상 들어야 확정 |
| debug_rate | 5.0 | 디버그 영상 주기(Hz). 보는 사람이 없으면 안 보냄 |
| model | `share/mobile_robot_perception/models/yolo11n-pose.pt` (launch) | YOLO-pose 모델 (저장소에 한 벌, 12-17) |
