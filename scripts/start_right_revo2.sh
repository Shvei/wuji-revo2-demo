#!/usr/bin/env bash
# 右手 Wuji Glove → 真实 Revo2 右手，全部六通道，speed + 启动回零 + 联合 RViz。
# 本脚本会启动真实硬件并回零；回零完成后仍按现有程序逻辑手动使能遥操。
set -eo pipefail

# 可以把真实手套 SN 填在这里，以后直接运行脚本即可，无需再次输入。
DEFAULT_GLOVE_SN="WG1KA06260812544"

usage() {
  cat <<'HELP'
用法：
  ./scripts/start_right_revo2.sh [右手手套真实SN]
  ./scripts/start_right_revo2.sh --help

SN 优先级：命令行 > GLOVE_SN 环境变量 > 脚本内 DEFAULT_GLOVE_SN > 提示输入。
可选环境变量（不用修改 demo.yaml）：
  ARM_MODEL     控制器类型，默认 nero
  FIRMWARE      pyAgxArm 固件选项，默认 default
  CAN_CHANNEL   已配置好的 CAN 接口，默认 can0
  DEMO_CONFIG   demo.yaml 的绝对路径，默认加载本工作空间源码配置

固定启动：右手、真实硬件、全部手指、speed、home_on_start=true、手套+Revo2 RViz。
注意：启动回零会发生真实运动；回零完成后仍需调用 bridge/enable 服务开始遥操。
HELP
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  -*) printf '未知选项：%s\n' "$1" >&2; usage >&2; exit 2 ;;
esac
if (( $# > 1 )); then
  usage >&2
  exit 2
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
cd "$WORKSPACE_ROOT"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  printf '找不到 ROS 2 Humble：/opt/ros/humble/setup.bash\n' >&2
  exit 1
fi
if [[ ! -f "$WORKSPACE_ROOT/install/local_setup.bash" ]]; then
  printf '工作空间尚未构建，请先运行：%s/scripts/build.sh\n' "$WORKSPACE_ROOT" >&2
  exit 1
fi

GLOVE_SN="${1:-${GLOVE_SN:-$DEFAULT_GLOVE_SN}}"
if [[ -z "$GLOVE_SN" ]]; then
  if ! read -r -p '请输入右手手套的实际 SN：' GLOVE_SN; then
    printf '\n未读取到手套 SN，请传入命令行参数或设置 GLOVE_SN。\n' >&2
    exit 2
  fi
fi
if [[ -z "$GLOVE_SN" ]]; then
  printf '手套 SN 不能为空。\n' >&2
  exit 2
fi

ARM_MODEL="${ARM_MODEL:-nero}"
FIRMWARE="${FIRMWARE:-default}"
CAN_CHANNEL="${CAN_CHANNEL:-can0}"
DEMO_CONFIG="${DEMO_CONFIG:-$WORKSPACE_ROOT/src/wuji_revo2_bringup/config/demo.yaml}"
if [[ ! -f "$DEMO_CONFIG" ]]; then
  printf '找不到配置文件：%s\n' "$DEMO_CONFIG" >&2
  exit 1
fi

# 与 build.sh 一致，优先使用系统 Python；不改变用户的 ROS_DOMAIN_ID。
export PATH="/usr/bin:/bin:$PATH"
source /opt/ros/humble/setup.bash
source "$WORKSPACE_ROOT/install/local_setup.bash"

printf '启动 Revo2 右手：全部六通道，speed，控制器=%s，固件=%s，CAN=%s\n' \
  "$ARM_MODEL" "$FIRMWARE" "$CAN_CHANNEL"
printf '配置：%s\n' "$DEMO_CONFIG"
printf '启动后将回零全部通道；回零完成后，用以下服务开始遥操：\n'
printf "ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: true}'\n"

# exec 让 Ctrl+C 直接交给 ROS launch；不另开驱动，不自动使能，不改速度/电流参数。
exec ros2 launch wuji_revo2_bringup teleop.launch.py \
  source:=glove side:=right "serial_number:=$GLOVE_SN" \
  hardware:=true "arm_model:=$ARM_MODEL" "firmware:=$FIRMWARE" "can_channel:=$CAN_CHANNEL" \
  glove_ns:=glove active_channel:=all control_mode:=speed home_on_start:=true \
  rviz:=true revo2_rviz:=true \
  "config:=$DEMO_CONFIG"
