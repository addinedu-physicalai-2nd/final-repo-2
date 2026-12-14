# mobile_robot_tools — 켜기·보기·기록 도구

| 명령 | 하는 일 |
|---|---|
| `robot` (= `ros2 run mobile_robot_tools robot`) | `robot.launch.xml` 을 켜고 터미널에는 사건 한 줄씩만 보이게 거름. 인자는 launch 그대로 (`robot dry_run:=true`) |
| `event_console` (robot 이 같이 켬) | `/robot/event` 를 시간과 함께 한 줄로, 켤 때 준비 점검(팔·카메라·마이크·바퀴·라이다·다가가기) |
| `handover_recorder` (robot 이 같이 켬) | 건네기 녹화: `~/handover_logs/<시각>-<작업>/` (video.mp4, frames.csv) |

`~/.bashrc` 별칭:
```bash
alias robot='source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash && ros2 run mobile_robot_tools robot'
```
