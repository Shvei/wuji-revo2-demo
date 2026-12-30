#!/usr/bin/env bash
# Optional solver environment only; never builds, connects, enables or moves hardware.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
venv=${AGX_VENV:-"$root/.venv-agx"}
if [[ "$venv" != /* ]]; then echo "AGX_VENV must be an absolute path" >&2; exit 2; fi
python=${AGX_SYSTEM_PYTHON:-/usr/bin/python3}
# ROS Humble binaries require their system interpreter, not Conda's Python.
"$python" -c 'import sys; assert sys.version_info[:2] == (3, 10), "AGX requires ROS Humble Python 3.10"'
"$python" -m pip --version >/dev/null || { echo "Install system python3-pip first" >&2; exit 2; }
# --without-pip works even when Ubuntu's python3.10-venv/ensurepip is absent.
"$python" -m venv --without-pip --system-site-packages "$venv"
"$venv/bin/python" -m pip install --upgrade 'pip==25.3'
"$venv/bin/python" -m pip install -r "$root/src/wuji_revo2_agx_retarget/requirements-agx.txt"
"$venv/bin/python" -c 'import numpy, scipy, numba, quaternion, pinocchio, proxsuite; print("AGX solver dependencies ready")'
printf '\nAGX Python: %s/bin/python\nNext: ./scripts/build.sh, then source install/local_setup.bash\n' "$venv"
printf 'Preview only: ros2 launch wuji_revo2_bringup teleop.launch.py source:=mock retarget_backend:=agx agx_python:=%s/bin/python\n' "$venv"
