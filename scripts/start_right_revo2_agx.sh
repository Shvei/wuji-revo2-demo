#!/usr/bin/env bash
# AGX: Wuji right glove -> real Revo2 right hand. Never enables automatically.
# Default: no startup homing. --home explicitly authorizes real homing motion.
set -eo pipefail

usage() {
  cat <<'HELP'
用法：
  ./scripts/start_right_revo2_agx.sh
  ./scripts/start_right_revo2_agx.sh [右手手套真实SN] [--dry-run] [--home]

默认不要求 SN：由 SDK 按右手扫描并连接唯一匹配的手套；如有多只匹配手套，可传入 SN 或设置 GLOVE_SN 指定设备。
默认：AGX、右手、全部六通道、speed、手套+Revo2 RViz，不回零、不自动使能。
  --dry-run   只打印命令，不加载驱动、不检查/连接设备、不启动 ROS 节点
  --home      明确允许启动时真实回零；回零后仍需手动使能
  --no-rviz   不启动 RViz，适合无桌面环境

可选环境变量：
  ARM_MODEL       默认 nero（沿用原真机脚本）
  FIRMWARE        默认 default
  CAN_CHANNEL     默认 can0；必须已配置并 UP，脚本不会改变接口
  ACTIVE_CHANNEL  默认 all；可先设 thumb_tip / thumb_base / index_finger 等单通道
  AGX_CONTROL_CONFIG  AGX 行程/速度配置的绝对路径，默认源码 config/revo2_control.yaml
  AGX_CONFIG      只含 agx_* 参数的绝对路径，默认源码 agx.yaml
  WUJI_AGX_PYTHON  AGX Python 3.10 的绝对路径，默认工作空间 .venv-agx/bin/python

注意：使能后会真实运动；--home 即使尚未使能遥操也会产生真实运动。
HELP
}

SN_ARG=""
DRY_RUN=false
HOME_ON_START=false
WITH_RVIZ=true
while (( $# )); do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --dry-run) DRY_RUN=true ;;
    --home) HOME_ON_START=true ;;
    --no-rviz) WITH_RVIZ=false ;;
    -*) printf '未知选项：%s\n' "$1" >&2; usage >&2; exit 2 ;;
    *)
      if [[ -n "$SN_ARG" ]]; then usage >&2; exit 2; fi
      SN_ARG="$1"
      ;;
  esac
  shift
done

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
cd "$WORKSPACE_ROOT"
GLOVE_SN="${SN_ARG:-${GLOVE_SN:-}}"
if [[ -n "$GLOVE_SN" && ( "$GLOVE_SN" =~ [[:space:]] || "${GLOVE_SN^^}" == YOUR_GLOVE_SN ) ]]; then
  printf 'SN 不得含空白或使用 YOUR_GLOVE_SN 占位符。\n' >&2
  exit 2
fi

ARM_MODEL="${ARM_MODEL:-nero}"
FIRMWARE="${FIRMWARE:-default}"
CAN_CHANNEL="${CAN_CHANNEL:-can0}"
ACTIVE_CHANNEL="${ACTIVE_CHANNEL:-all}"
# Do not silently drop an operator's previous travel calibration, or inherit the
# original backend's DEMO_CONFIG. Require explicit migration to the new name.
if [[ -n "${DEMO_CONFIG:-}" && -z "${AGX_CONTROL_CONFIG:-}" ]]; then
  printf 'AGX 配置已独立：本脚本不再使用 DEMO_CONFIG。请显式设置 AGX_CONTROL_CONFIG，或取消 DEMO_CONFIG 后使用独立默认配置。\n' >&2
  exit 2
fi
AGX_CONTROL_CONFIG="${AGX_CONTROL_CONFIG:-$WORKSPACE_ROOT/src/wuji_revo2_agx_retarget/config/revo2_control.yaml}"
AGX_CONFIG="${AGX_CONFIG:-$WORKSPACE_ROOT/src/wuji_revo2_agx_retarget/config/agx.yaml}"
AGX_PYTHON="${WUJI_AGX_PYTHON:-$WORKSPACE_ROOT/.venv-agx/bin/python}"
case "$ACTIVE_CHANNEL" in
  all|thumb_tip|thumb_base|index_finger|middle_finger|ring_finger|pinky_finger) ;;
  *) printf '无效 ACTIVE_CHANNEL：%s\n' "$ACTIVE_CHANNEL" >&2; exit 2 ;;
esac
if [[ ! "$CAN_CHANNEL" =~ ^[[:alnum:]_.:-]+$ ]]; then
  printf 'CAN_CHANNEL 必须是有效的 SocketCAN 接口名。\n' >&2; exit 2
fi
for config in "$AGX_CONTROL_CONFIG" "$AGX_CONFIG"; do
  if [[ "$config" != /* || ! -f "$config" ]]; then
    printf '配置必须是存在的绝对路径：%s\n' "$config" >&2; exit 2
  fi
done
if [[ "$AGX_PYTHON" != /* ]]; then
  printf 'WUJI_AGX_PYTHON 必须是绝对路径。\n' >&2; exit 2
fi

command=(ros2 launch wuji_revo2_bringup teleop.launch.py
  source:=glove side:=right)
if [[ -n "$GLOVE_SN" ]]; then command+=("serial_number:=$GLOVE_SN"); fi
command+=(retarget_backend:=agx "agx_python:=$AGX_PYTHON" "agx_config:=$AGX_CONFIG"
  hardware:=true "arm_model:=$ARM_MODEL" "firmware:=$FIRMWARE" "can_channel:=$CAN_CHANNEL"
  glove_ns:=glove "active_channel:=$ACTIVE_CHANNEL" control_mode:=speed
  "home_on_start:=$HOME_ON_START" "rviz:=$WITH_RVIZ" "revo2_rviz:=$WITH_RVIZ"
  "config:=$AGX_CONTROL_CONFIG")

printf 'AGX 真机右手：控制器=%s，固件=%s，CAN=%s，通道=%s\n' \
  "$ARM_MODEL" "$FIRMWARE" "$CAN_CHANNEL" "$ACTIVE_CHANNEL"
printf 'AGX 行程/速度配置：%s\nAGX 算法入口配置：%s\n' "$AGX_CONTROL_CONFIG" "$AGX_CONFIG"
if [[ -z "$GLOVE_SN" ]]; then
  printf '未指定 SN：SDK 将按右手自动发现设备；如有多只匹配手套，请指定 SN。\n'
fi
if [[ "$HOME_ON_START" == true ]]; then
  printf '警告：已选择 --home，启动时选中通道会发生真实回零运动。\n'
else
  printf '默认不回零、不自动使能；确认目标、反馈和周围安全后再手动使能。\n'
fi
printf '启动命令：\n'
printf '%q ' "${command[@]}"
printf '\n'
if [[ "$DRY_RUN" == true ]]; then
  printf 'dry-run：以上命令未执行，未连接设备。\n'
  exit 0
fi

if [[ ! -f /opt/ros/humble/setup.bash || ! -f "$WORKSPACE_ROOT/install/local_setup.bash" ]]; then
  printf '请先安装 ROS Humble 并执行 ./scripts/build.sh。\n' >&2; exit 1
fi
if [[ ! -x "$AGX_PYTHON" ]]; then
  printf '找不到 AGX Python，请先执行 ./scripts/setup_agx.sh。\n' >&2; exit 1
fi
# Preflight imports only; do not create a solver, device SDK session or CAN connection.
"$AGX_PYTHON" -c 'import sys; assert sys.version_info[:2] == (3, 10), "AGX requires Python 3.10"; import numpy, scipy, numba, quaternion, pinocchio, proxsuite' || {
  printf 'AGX 依赖不可用，请检查 ./scripts/setup_agx.sh 和 WUJI_AGX_PYTHON。\n' >&2; exit 1;
}
if [[ ! -r "/sys/class/net/$CAN_CHANNEL/flags" ]]; then
  printf '找不到 CAN 接口 %s，请先按硬件流程配置；本脚本不会创建接口。\n' "$CAN_CHANNEL" >&2; exit 1
fi
FLAGS=$(cat "/sys/class/net/$CAN_CHANNEL/flags")
if (( (FLAGS & 1) == 0 )); then
  printf 'CAN 接口 %s 未 UP，拒绝连接。请先配置并确认接口、接线与供电。\n' "$CAN_CHANNEL" >&2; exit 1
fi

export PATH="/usr/bin:/bin:$PATH"
source /opt/ros/humble/setup.bash
source "$WORKSPACE_ROOT/install/local_setup.bash"
printf '等待 AGX 初始化、目标和反馈正常；不要在初始化期间使能。\n'
if [[ "$HOME_ON_START" == true ]]; then printf '请等 Startup homing complete 后再使能。\n'; fi
printf "手动使能：ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: true}'\n"
printf "禁用遥操：ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: false}'\n"
exec "${command[@]}"
