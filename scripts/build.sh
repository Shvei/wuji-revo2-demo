#!/usr/bin/env bash
# Build only against ROS Humble. Do not source a different copy of wuji_msgs here.
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH="/usr/bin:/bin:$PATH"
# 避免 ~/.local 中的新版 setuptools 覆盖系统版本，导致 colcon 的 develop --editable 失败。
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
# Prefer the exact SDK cached for this architecture; otherwise upstream fetches
# and verifies the manifest-pinned release. A user-supplied extracted SDK wins.
arch=$(uname -m)
root=${WUJI_SDK_ROOT:-"$PWD/.cache/wuji-sdk-c-2026.10.12-${arch}-linux-gnu"}
args=()
if [[ -n ${WUJI_SDK_ROOT:-} || -d $root ]]; then args+=("-DWUJI_SDK_ROOT=$root"); fi
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
colcon build --base-paths src --packages-up-to wuji_revo2_bringup --symlink-install \
  --parallel-workers 3 --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 "${args[@]}"
