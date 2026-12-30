#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH="/usr/bin:/bin:$PATH"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=157
# The manual probe opens real can0 at import time; the legacy sweep test imports it too.
echo 'Offline run: excluding the manual SDK probe and its importing sweep test.'
/usr/bin/python3 -m pytest -q --ignore=src/wuji_revo2_bringup/test/test_revo2_sdk.py \
  --ignore=src/wuji_revo2_bringup/test/test_sdk_sweep.py src/{revo2_command_model,revo2_pyagx_bridge,wuji_revo2_retarget,wuji_revo2_bringup,wuji_glove_rviz,revo2_feedback_rviz}/test
