"""组合两套单手遥操链路，分别连接左右手设备。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_hands(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    common_args = {
        "source": arg("source"),
        "hardware": arg("hardware"),
        "arm_model": arg("arm_model"),
        "firmware": arg("firmware"),
        "hand_transport": arg("hand_transport"),
        "control_mode": arg("control_mode"),
        "retarget_backend": arg("retarget_backend"),
        "revo2_rviz": arg("revo2_rviz"),
        # 双手入口只连接设备，启动时不做可能引发运动的回零。
        "home_on_start": "false",
        # 离线预览不加载桥接器，也不继承双手真机入口的自动使能默认值。
        "auto_enable": arg("auto_enable") if arg("hardware") == "true" else "false",
    }
    if common_args["hand_transport"] != "classic":
        raise ValueError("Only classic Revo2 transport is supported")
    hand_args = {}
    for side in ("left", "right"):
        hand_args[side] = {
            "side": side,
            "glove_ns": f"/glove/{side}",
            "serial_number": arg(f"{side}_serial_number"),
            "can_channel": arg(f"{side}_can_channel"),
            "config": arg(f"{side}_config"),
        }

    # 在启动任意一侧前检查两侧的设备绑定，避免留下半套遥操链路。
    if common_args["source"] == "glove":
        left_serial = hand_args["left"]["serial_number"].upper()
        right_serial = hand_args["right"]["serial_number"].upper()
        if "YOUR_GLOVE_SN" in (left_serial, right_serial):
            raise ValueError("Use real glove serial numbers or set them empty to discover by hand side.")
        if left_serial and left_serial == right_serial:
            raise ValueError("left_serial_number and right_serial_number must be different.")

    if common_args["hardware"] == "true":
        if common_args["source"] != "glove":
            raise ValueError("hardware:=true requires source:=glove.")
        if not common_args["arm_model"] or not common_args["firmware"]:
            raise ValueError("hardware:=true requires arm_model and firmware.")
        left_can = hand_args["left"]["can_channel"]
        right_can = hand_args["right"]["can_channel"]
        if not left_can or not right_can or left_can == right_can:
            raise ValueError("Set left_can_channel and right_can_channel to two distinct CAN interfaces.")

    bringup_share = Path(get_package_share_directory("wuji_revo2_bringup"))
    teleop_launch = str(bringup_share / "launch" / "teleop.launch.py")
    actions = []
    for args in hand_args.values():
        actions.append(GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(teleop_launch),
                launch_arguments={**common_args, **args}.items(),
            ),
        ]))
    return actions


def generate_launch_description():
    # 双手默认在输入和反馈检查通过后自动遥操，但不自动回零。
    arguments = [
        DeclareLaunchArgument("source", default_value="glove", choices=["mock", "glove"],
                              description="Input source; offline preview requires source:=mock hardware:=false."),
        DeclareLaunchArgument("hardware", default_value="true", choices=["true", "false"],
                              description="Connect Revo2 hardware; never automatically home. See auto_enable for teleoperation."),
        DeclareLaunchArgument("auto_enable", default_value="true", choices=["true", "false"],
                              description="Automatically enable both teleop bridges after valid input/feedback; false keeps manual enable."),
        DeclareLaunchArgument("arm_model", default_value="nero", description="pyAgxArm controller model for both Revo2 hands."),
        DeclareLaunchArgument("firmware", default_value="default", description="pyAgxArm firmware option for both controllers."),
        DeclareLaunchArgument("hand_transport", default_value="classic", choices=["classic"],
                              description="Classic-CAN Revo2 only; this argument may be omitted."),
        DeclareLaunchArgument("control_mode", default_value="", choices=["", "position", "speed"],
                              description="Override both bridges when using hardware; omit to use their YAML files."),
        DeclareLaunchArgument("retarget_backend", default_value="current", choices=["current", "agx"]),
        DeclareLaunchArgument("revo2_rviz", default_value="false", choices=["true", "false"],
                              description="Open one feedback RViz window per hand; requires hardware:=true."),
    ]
    hand_defaults = {
        "left": {
            "serial_number": "WG1JA01B9T8D2013",
            "can_channel": "canfl",
        },
        "right": {
            "serial_number": "WG1KA06260812544",
            "can_channel": "canfr",
        },
    }
    for side, defaults in hand_defaults.items():
        arguments.extend([
            DeclareLaunchArgument(f"{side}_serial_number", default_value=defaults["serial_number"],
                                  description=f"{side} glove SN; set empty to discover by hand side."),
            DeclareLaunchArgument(f"{side}_can_channel", default_value=defaults["can_channel"],
                                  description=f"SocketCAN interface for the {side} Revo2; required with hardware."),
            DeclareLaunchArgument(f"{side}_config", default_value="",
                                  description=f"Control/calibration YAML for the {side} hand; omit for the backend default."),
        ])
    return LaunchDescription([*arguments, OpaqueFunction(function=launch_hands)])
