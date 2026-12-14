#!/usr/bin/env bash
# 모방학습 ROS 방식 환경 (D30): ROS Jazzy(파이썬 3.12) + LeRobot 을 한 venv 에. il venv(3.10) 를 대신함.
#   [노트북, 빈 터미널, venv 없이]  bash ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/scripts/setup_il_ros_env.sh
# - --system-site-packages: rclpy·메시지 등 ROS 패키지를 그대로 씀
# - numpy 는 venv 안에서만 2.x (LeRobot 의 rerun-sdk 가 numpy>=2 를 요구). rclpy·메시지는 numpy 를 안 써서 괜찮음.
#   (numpy 1.x 로 묶은 ROS 확장(cv_bridge 등)은 이 venv 에서 쓰지 않음. 시스템·mobile_robot venv 는 그대로 1.26)
# - LeRobot 은 이미 받아 둔 소스(~/il_ws/src/lerobot, v0.4.4)를 그대로 설치
set -e
V=~/venvs/il_ros
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages "$V"
source "$V/bin/activate"
pip install --upgrade pip
pip install -e ~/il_ws/src/lerobot
# 시스템 pandas·scipy 는 numpy 1.x 용으로 만들어져 numpy 2 와 함께 못 씀 → venv 안에 numpy 2 용으로 따로 (12-08)
pip install --ignore-installed "pandas>=2.2.3" "scipy>=1.13" numexpr bottleneck "numpy>=2,<2.3"   # 시스템 것이 있어도 venv 에 numpy 2 용으로
python - <<'PY'
import numpy, rclpy, torch, lerobot, cv2, pandas, datasets
from lerobot.datasets.lerobot_dataset import LeRobotDataset
print('numpy', numpy.__version__, '| torch', torch.__version__, '| cuda', torch.cuda.is_available(),
      '| lerobot', getattr(lerobot, '__version__', '?'), '| cv2', cv2.__version__)
PY
echo "완료: source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash && source $V/bin/activate"
