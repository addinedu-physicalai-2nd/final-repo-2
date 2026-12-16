# mobile_robot_approach

손 든 사람에게 다가가는 노드 (`approach_node`). 노트북에서 실행하고, 빅핑키에는 `/cmd_vel`만 보냅니다.

```
/person/target (방향) ─┐
                       ├─▶ approach_node ──▶ /cmd_vel ──▶ 빅핑키
/scan_filtered (거리) ─┘
```

1. 카메라 방향 ± 6° 안의 라이다 점 중 가장 가까운 덩어리(다리) = 사람 위치
2. 20° 넘게 틀어져 있으면 제자리 회전, 아니면 회전하면서 전진
3. 속도: 멀리서 0.15 m/s → 1.0 m부터 감속 → 0.5 m 앞에서 0.05 m/s로 정지 (SR-17). 회전 최대 0.4 rad/s
4. 방향이 틀어져 있을수록 전진 속도를 더 줄임

## 안전장치
- **기본은 꺼짐 + dry_run.** 둘 다 풀어야 로봇이 움직임
- 대상이나 라이다가 0.5초 넘게 끊기면 정지 / 전진 안 함
- 빅핑키 bringup의 cmd_vel 타임아웃(0.5초) 덕분에 노트북 쪽이 죽어도 로봇은 멈춤
- **팔이 작업 중이면 안 움직임** (`/arm/state`가 moving_support·supporting·moving_done·stopped·error)
  - 켜기 요청은 거절하고 `/robot/say`로 "작업 중이에요 …"를 보냄
  - 따라가는 중에 팔이 작업을 시작하면 멈추고 꺼짐
  - `/arm/state`가 2초 넘게 안 오면(팔 노드를 안 켰으면) 막지 않음

## 책상 테스트 [노트북] (로봇 없이, 안 움직임)
```bash
ros2 launch mobile_robot_perception raised_hand.launch.xml          # 터미널 1
ros2 run mobile_robot_approach approach_node                           # 터미널 2 (dry_run 기본)
ros2 service call /follow/enable std_srvs/srv/SetBool "{data: true}"   # 터미널 3
ros2 topic echo /follow/cmd_vel_preview                          # 터미널 3
```
라이다가 없으니 `TURN_ONLY` 상태로 회전 명령만 나옵니다. 화면 왼쪽에 서면 angular.z가 +, 오른쪽이면 −.

## 실제 주행 (빅핑키에 올린 뒤)
```bash
ros2 run mobile_robot_approach approach_node --ros-args -p dry_run:=false \
  -p camera_x:=0.20 -p camera_y:=0.0 -p camera_yaw_deg:=0.0
```
`camera_x/y/yaw`는 노트북 카메라의 실제 위치 (base_link 기준, m / 도).

## 부드럽게 다가가기 (`smooth.py`, 2026-11-27)
예전에는 뚝뚝 끊겼음 (사람이 살짝 좌우로 움직이면 멈췄다 갔다). 원인과 고친 것:

| 원인 | 고친 것 | 파라미터 (기본값) |
|---|---|---|
| 측정값(카메라 방향·라이다 거리)이 흔들림 | 저역 필터 | `filter_tau_heading` 0.3 s, `filter_tau_dist` 0.25 s |
| 몇 도 흔들려도 바로 따라 틀었음 | 방향 데드밴드 | `heading_deadband_deg` 4° |
| 20° 넘으면 '제자리 회전'으로 확 바뀌어 멈춤 | 틀어진 만큼 전진 속도를 연속으로 줄임 | `full_stop_heading_deg` 45° |
| 한 프레임 놓치면 바로 0 | 잠깐은 마지막 추정으로 계속 (속도 절반) | `hold_time` 0.8 s |
| 정지 거리 근처에서 멈췄다 갔다 | 히스테리시스 | `restart_margin` 0.15 m |
| 속도가 한 번에 바뀜 | 가속도 제한, 제어 주기 10 → 20 Hz | `lin_acc` 0.25 / `lin_dec` 0.5 m/s², `ang_acc` 1.0 / `ang_dec` 2.0 rad/s² |

시뮬레이션 (사람이 3 m 앞에서 ±0.4 m 좌우로 흔들림, 프레임 12% 놓침, 25초): 멈췄다 가기 **38회 → 0회**, 한 번에 바뀌는 속도 최대 0.15 → 0.025 m/s, 회전 0.40 → 0.05 rad/s. 도착 거리는 같음 (0.65 m)
앞에 물체가 있을 때(`BLOCKED`)와 끄기·팔 작업 시작은 가속도 제한 없이 즉시 정지.
