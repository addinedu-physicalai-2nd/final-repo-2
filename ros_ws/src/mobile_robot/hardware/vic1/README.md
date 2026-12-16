# 빅핑키(vic1) 로봇 쪽 설정 (12-16, D126) — 저장소 밖(빅핑키)에 둔 것의 기록·원본

## 1. 노트북 ↔ 빅핑키 랜선 (로봇 안은 유선, 밖은 와이파이)
12-16 실측: 와이파이로는 빅핑키 TF 가 가끔 1~2초 몰려 와서(최대 2.3초) Nav2 controller 가 목표를 버림 (map→odom too old).
랜선 뒤 ping 0.23 ms, 라이다 늦음 흔들림 0.017 → 0.001초, 와이파이 중복 0 (랜 610 KB · 와이파이 4 KB / 5초).
```bash
# 노트북 (eno1)
sudo nmcli con add type ethernet ifname eno1 con-name robot-lan ipv4.method manual ipv4.addresses 192.168.100.1/24 \
  ipv4.never-default yes ipv6.method disabled connection.autoconnect-priority 10 && sudo nmcli con up robot-lan
# 빅핑키 (eth0)
sudo nmcli con add type ethernet ifname eth0 con-name robot-lan ipv4.method manual ipv4.addresses 192.168.100.2/24 \
  ipv4.never-default yes ipv6.method disabled connection.autoconnect-priority 10 && sudo nmcli con up robot-lan
# 빅핑키: fastdds_lan.xml → ~/fastdds_lan.xml, bashrc_robot_lan.sh 내용 → ~/.bashrc 끝
```
- 게이트웨이 없음 → 인터넷·ssh·5090(팀 main_service) 은 와이파이 그대로. 되돌리기: `sudo nmcli con delete robot-lan`
- **선을 꽂거나 뺀 뒤엔 빅핑키 새 터미널에서 bringup 다시** (접속할 때 🔌/📶 로 어느 쪽인지 보임)
- amcl `transform_tolerance` 2.0 (nav2_params_vic1.yaml) 은 선 없이 와이파이로 쓸 때를 위해 남김

## 2. 바퀴 사이 거리 WHEEL_BASE 0.475 → 0.505 (빅핑키 제조사 bringup.py)
- `~/vicpinky_ws/src/vic_pinky/vicpinky_bringup/vicpinky_bringup/bringup.py` 37줄, 원본 `bringup.py.bak_wheelbase_0475`, 고친 뒤 빅핑키에서 `colcon build --packages-select vicpinky_bringup`
- 근거: 도킹 id10 으로 잰 회전 (D113·D114) — odom 10° 에 실제 9.31~9.70° = ×0.940 → 0.475 / 0.940 = 0.505 (자로 잰 값이 아니라 실제 회전으로 잰 유효 값, UMBmark)
- 효과: odom·Nav2 명령 회전이 실제와 같아짐 (전엔 Nav2 한 바퀴 = 실제 338°). 도킹 회전 보정 파일 `~/dock_snaps/odom_calib.json`(×0.94) 은 뺌 → 두 번 고치지 않게
- 실기 (12-16 14:04·14:09): 0.505 + 보정 없음으로 도킹 앞뒤 +0.6·−0.2 mm, 옆 +9.9·+1.8 mm, −0.38·−0.02°
- 되돌리기: 백업 파일로 바꾸고 다시 빌드 + `~/dock_snaps/odom_calib_x0.940_before_wheelbase.json` → `odom_calib.json`
- 노트북의 제조사 복사본(`~/vicpinky_ws/src/vic_pinky`)은 0.441 — 빅핑키 것과 버전이 다름, bringup 은 빅핑키 것이 돎
