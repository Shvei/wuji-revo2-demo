"""source:=mock | glove | topics; only source:=glove can create the live bridge."""

import os
import shlex
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "wuji_revo2_bringup"


def build_nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    side, source, live = arg("side"), arg("source"), arg("hardware") == "true"
    serial, arm, fw, can = (
        arg(k) for k in ("serial_number", "arm_model", "firmware", "can_channel")
    )
    if source == "glove" and serial.upper() == "YOUR_GLOVE_SN":
        raise ValueError(
            "serial_number:=YOUR_GLOVE_SN is an example, not a device serial number. "
            "Use the actual SN on the glove label or in the SDK discovery log."
        )
    transport = LaunchConfiguration("hand_transport", default="classic").perform(context).strip()
    if transport != "classic":
        raise ValueError("Only classic Revo2 transport is supported")
    if live and (source != "glove" or not all((arm, fw, can))):
        raise ValueError(
            "hardware requires source:=glove plus arm_model, firmware and can_channel"
        )
    robot_view = context.launch_configurations.get("revo2_rviz", "false") == "true"
    if robot_view and not live:
        raise ValueError("revo2_rviz requires hardware:=true; actual robot feedback is not a glove preview")
    home = arg("home_on_start") == "true"
    if home and not live:
        raise ValueError("home_on_start requires hardware:=true with source:=glove")
    auto_arg = LaunchConfiguration("auto_enable", default="false").perform(context).strip()
    if auto_arg not in ("true", "false"):
        raise ValueError("auto_enable must be true or false")
    auto_enable = auto_arg == "true"
    if auto_enable and not live:
        raise ValueError("auto_enable requires hardware:=true with source:=glove")
    # An omitted override must not shadow a custom rate from config:=... .
    overrides = {}
    mode = arg("control_mode")
    if mode:
        if not live or mode not in ("position", "speed"):
            raise ValueError("control_mode requires hardware:=true and must be position or speed")
        overrides["control_mode"] = mode
    rate_arg = arg("max_units_per_s")
    if rate_arg:
        if not live:
            raise ValueError("max_units_per_s only applies to the hardware bridge, not the preview")
        try:
            rate = float(rate_arg)
        except ValueError as exc:
            raise ValueError("max_units_per_s must be a number in (0, 100]") from exc
        if not 0 < rate <= 100:
            raise ValueError("max_units_per_s must be a number in (0, 100]")
        overrides["max_units_per_s"] = rate
    # Thumb retargeting is independent of the bridge control_mode. Empty means
    # keep the operator YAML; an explicit value only overrides the retarget node.
    thumb_mode = LaunchConfiguration("thumb_mode", default="").perform(context).strip()
    if thumb_mode and thumb_mode not in ("joint_thumb", "revo2_legacy", "revo3_thumb"):
        raise ValueError("thumb_mode must be joint_thumb or revo2_legacy; "
                         "revo3_thumb is a compatibility alias; omit to use config")
    backend = LaunchConfiguration("retarget_backend", default="current").perform(context).strip()
    if backend not in ("current", "agx"):
        raise ValueError("retarget_backend must be current or agx")
    if backend == "agx" and thumb_mode:
        raise ValueError("thumb_mode only applies to retarget_backend:=current, not AGX")
    group = "live" if live else "preview"
    ns = f"/revo2_demo/{group}/{side}"
    glove_ns = f"/wuji_revo2_mock/{side}" if source == "mock" else "/" + arg("glove_ns").strip("/")
    if glove_ns == "/":
        raise ValueError("glove_ns must not be empty")
    if source != "mock" and glove_ns.startswith("/wuji_revo2_mock"):
        raise ValueError("reserved mock namespace cannot be used as a real glove input")
    # An explicit operator file still applies to both nodes of the selected
    # backend. Without one, current and AGX have independent control profiles.
    config_path = LaunchConfiguration("config", default="").perform(context).strip()
    if not config_path:
        package, filename = ((PKG, "demo.yaml") if backend == "current" else
                             ("wuji_revo2_agx_retarget", "revo2_control.yaml"))
        config_path = os.path.join(get_package_share_directory(package), "config", filename)
    config = [config_path, {"side": side}]
    nodes = []

    def node(package, executable, name, namespace, parameters, **kwargs):
        return Node(
            package=package,
            executable=executable,
            name=name,
            namespace=namespace,
            output="screen",
            parameters=parameters,
            respawn=False,
            on_exit=[EmitEvent(event=Shutdown(reason=f"{name} exited"))],
            **kwargs,
        )

    if source == "mock":
        nodes.append(node(PKG, "mock_glove", "mock_glove", glove_ns, [{"side": side}]))
    elif source == "glove":
        args = {
            "namespace": glove_ns,
            "hand_side": side,
            "publish_skeleton": "true",
            "publish_wrist_transform": "true",  # An RViz viewer may attach later.
            **{
                f"publish_{k}": "false"
                for k in (
                    "emf_poses",
                    "tip_poses",
                    "imu",
                    "tactile",
                    "tactile_residual",
                    "tactile_binary",
                    "tactile_zones",
                    "tactile_points",
                )
            },
        }
        if serial:
            args["serial_number"] = serial
        glove_launch = os.path.join(get_package_share_directory(PKG), "launch", "glove.launch.py")
        nodes.append(
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(glove_launch), launch_arguments=args.items()
                    )
                ],
            )
        )
    if backend == "agx":
        agx_share = get_package_share_directory("wuji_revo2_agx_retarget")
        agx_config = LaunchConfiguration("agx_config", default="").perform(context).strip()
        agx_config = agx_config or os.path.join(agx_share, "config", "agx.yaml")
        from wuji_revo2_agx_retarget.config import validate_parameter_overlay
        validate_parameter_overlay(agx_config)
        python = LaunchConfiguration("agx_python", default="").perform(context).strip()
        python = python or os.environ.get("WUJI_AGX_PYTHON", "")
        if not python:
            # Supports both isolated and merged colcon installs, without assuming
            # the caller's cwd or changing the interpreter of any legacy node.
            for parent in Path(agx_share).parents:
                candidate = parent / ".venv-agx/bin/python"
                if candidate.is_file():
                    python = str(candidate)
                    break
        prefix = {}
        if python:
            python = os.path.expanduser(python)
            if not os.path.isabs(python) or not os.path.isfile(python) or not os.access(python, os.X_OK):
                raise ValueError("agx_python must be an absolute executable Python path")
            prefix["prefix"] = shlex.quote(python)
        nodes.append(node(
            "wuji_revo2_agx_retarget", "agx_retarget", "retarget", ns,
            [config_path, agx_config, {"side": side}],
            remappings=[("hand_skeleton", glove_ns + "/hand_skeleton")], **prefix,
        ))
    else:
        nodes.append(
            node(
                "wuji_revo2_retarget",
                "retarget",
                "retarget",
                ns,
                [*config, {"thumb_mode": thumb_mode}] if thumb_mode else config,
                remappings=[(k, glove_ns + "/" + k) for k in ("hand_skeleton", "joint_angles")],
            )
        )
    if arg("rviz") == "true" and not robot_view:
        view = os.path.join(
            get_package_share_directory("wuji_glove_rviz"), "launch", "glove_view.launch.py"
        )
        view_args = {"glove_ns": glove_ns, "side": side, "pose_mode": arg("pose_mode")}
        nodes.append(GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(view), launch_arguments=view_args.items(),
        )]))
    if robot_view:
        view_share = get_package_share_directory("revo2_feedback_rviz")
        view = os.path.join(view_share, "launch", "revo2_view.launch.py")
        nodes.append(GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(view), launch_arguments={
                "side": side, "glove_ns": glove_ns, "pose_mode": arg("pose_mode"),
                "feedback_topic": ns + "/bridge/feedback_position", "with_glove": "true",
                # Do not inherit this launch's demo.yaml as the display calibration.
                "config": os.path.join(view_share, "config", "feedback.yaml"),
            }.items(),
        )]))
    if live:
        nodes.append(
            node(
                "revo2_pyagx_bridge",
                "revo2_bridge",
                "bridge",
                ns,
                [
                    *config,
                    {
                        "allow_hardware": True,
                        "arm_model": arm,
                        "firmware": fw,
                        "can_channel": can,
                        "hand_transport": transport,
                        "active_channel": arg("active_channel"),
                        "home_on_start": home,
                        "auto_enable": auto_enable,
                        **overrides,
                    },
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "source", default_value="mock", choices=["mock", "glove", "topics"]
            ),
            DeclareLaunchArgument("side", default_value="right", choices=["left", "right"]),
            DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"],
                                  description="Observe the input glove in RViz; never enables hardware."),
            DeclareLaunchArgument("revo2_rviz", default_value="false", choices=["true", "false"],
                                  description="Show measured Revo2 feedback and the glove in one read-only RViz; hardware pipeline only."),
            DeclareLaunchArgument("pose_mode", default_value="sdk", choices=["sdk", "fixed"],
                                  description="RViz wrist orientation; fixed is for old recordings."),
            DeclareLaunchArgument("hardware", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("control_mode", default_value="", choices=["", "position", "speed"],
                                  description="Hardware teleop: position or feedback PD via speed_ctrl; "
                                              "omit to use config. Explicit startup homing is position-only."),
            DeclareLaunchArgument("retarget_backend", default_value="current", choices=["current", "agx"],
                                  description="current preserves the existing mappings; agx optimizes Wuji skeleton geometry. "
                                              "Does not change or enable the Revo2 bridge."),
            DeclareLaunchArgument("agx_config", default_value="",
                                  description="AGX-only parameter overlay; omit to use its bundled agx.yaml. "
                                              "Keep shared travel/control parameters in config."),
            DeclareLaunchArgument("agx_python", default_value="",
                                  description="Optional absolute AGX Python 3.10 interpreter; auto-discovers workspace .venv-agx. "
                                              "Affects only the AGX node, never the glove/bridge."),
            DeclareLaunchArgument("thumb_mode", default_value="",
                                  choices=["", "joint_thumb", "revo2_legacy", "revo3_thumb"],
                                  description="Revo2 thumb retargeting only: joint_thumb=new Wuji joint mapping; "
                                              "revo2_legacy=previous bone-chain flexion + root IK. "
                                              "revo3_thumb is a compatibility alias, not a Revo3 driver. "
                                              "Omit to use config; can also switch via the live retarget parameter. "
                                              "Does not change bridge position/speed control_mode."),
            DeclareLaunchArgument("max_units_per_s", default_value="",
                                  description="Position mode/homing slew rate in SDK units/s, not used by speed PD. "
                                              "Omit to use config. Homing is still capped at 15 units/s."),
            DeclareLaunchArgument("home_on_start", default_value="false", choices=["true", "false"],
                                  description="Motion opt-in: home selected Revo2 channels to SDK position 0 once; auto_enable is separate."),
            DeclareLaunchArgument("auto_enable", default_value="false", choices=["true", "false"],
                                  description="Motion opt-in: enable teleop once feedback and fresh input are valid; faults require manual recovery."),
            DeclareLaunchArgument("glove_ns", default_value="glove"),
            DeclareLaunchArgument("serial_number", default_value="",
                                  description="Optional Wuji Glove SN; omit to auto-discover the requested hand side. "
                                              "If multiple matching gloves are found, specify the SN."),
            DeclareLaunchArgument("arm_model", default_value=""),
            DeclareLaunchArgument("firmware", default_value=""),
            DeclareLaunchArgument("can_channel", default_value=""),
            DeclareLaunchArgument("hand_transport", default_value="classic", choices=["classic"],
                                  description="Classic-CAN Revo2 only; retained for compatibility with existing classic launch commands."),
            DeclareLaunchArgument(
                "active_channel",
                default_value="all",
                choices=[
                    "all",
                    "thumb_tip",
                    "thumb_base",
                    "index_finger",
                    "middle_finger",
                    "ring_finger",
                    "pinky_finger",
                ],
                description="Inactive channels hold their initial positions in position mode, or receive zero speed.",
            ),
            DeclareLaunchArgument(
                "config", default_value="",
                description="Control/calibration file for the selected backend. Omit for "
                            "current: bringup/config/demo.yaml; "
                            "agx: agx_retarget/config/revo2_control.yaml. "
                            "Retarget and bridge always receive the same selected file."
            ),
            OpaqueFunction(function=build_nodes),
        ]
    )
