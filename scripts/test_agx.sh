#!/usr/bin/env bash
# Explicitly selected unit tests + mock DDS preview. No hardware/operator scripts.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/local_setup.bash
python=${WUJI_AGX_PYTHON:-"$PWD/.venv-agx/bin/python"}
if [[ ! -x "$python" ]]; then echo "Run ./scripts/setup_agx.sh first" >&2; exit 2; fi
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((130 + $$ % 60))}
"$python" -m pytest -q -p no:cacheprovider src/wuji_revo2_agx_retarget/test
/usr/bin/python3 -m pytest -q -p no:cacheprovider \
  src/wuji_revo2_retarget/test src/revo2_command_model/test \
  src/wuji_revo2_bringup/test/test_agx_launch.py \
  src/wuji_revo2_bringup/test/test_start_right_revo2_agx_script.py \
  src/wuji_revo2_bringup/test/test_save_demo_params.py
