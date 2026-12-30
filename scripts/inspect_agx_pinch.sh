#!/usr/bin/env bash
# Passive ROS topic subscription only. No SDK, CAN, enable, home or commands.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/local_setup.bash
exec /usr/bin/python3 -m wuji_revo2_agx_retarget.pinch_inspector "$@"
