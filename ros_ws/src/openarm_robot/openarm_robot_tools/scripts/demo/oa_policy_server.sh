#!/bin/bash
# policy_server 실행 (LeRobot venv). oa_nodes(openarm.launch.xml)가 같이 띄움. 따로 띄울 땐: bash ~/dev_ws/edu_openarm/oa_policy_server.sh
WS=~/dev_ws/edu_openarm
source "$WS/.venv_lerobot/bin/activate"
source "$WS/install/setup.bash"
exec env PYTHONUNBUFFERED=1 python3 "$WS/policy_server.py" "$@"
