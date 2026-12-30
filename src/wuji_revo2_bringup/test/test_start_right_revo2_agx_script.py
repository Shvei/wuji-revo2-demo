"""Dry-run only: never source ROS, construct SDK sessions or access CAN devices."""

import os
from pathlib import Path
import shlex
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts/start_right_revo2_agx.sh"


def run(*args, **changes):
    env = os.environ.copy()
    for key in ("GLOVE_SN", "ARM_MODEL", "FIRMWARE", "CAN_CHANNEL", "ACTIVE_CHANNEL",
                "DEMO_CONFIG", "AGX_CONTROL_CONFIG", "AGX_CONFIG", "WUJI_AGX_PYTHON"):
        env.pop(key, None)
    env.update(changes)
    return subprocess.run(["/bin/bash", str(SCRIPT), *args], env=env, cwd="/tmp",
                          input="", capture_output=True, text=True, timeout=5)


def command(result):
    assert result.returncode == 0, result.stderr
    return shlex.split(next(line for line in result.stdout.splitlines() if line.startswith("ros2 launch ")))


def test_default_without_sn_does_not_prompt_and_uses_driver_discovery():
    result = run("--dry-run")
    cmd = command(result)
    assert not any(arg.startswith("serial_number:=") for arg in cmd)
    assert "SDK 将按右手自动发现设备" in result.stdout
    assert "请输入" not in result.stdout


def test_default_is_agx_real_hardware_without_homing_or_auto_enable():
    result = run("offline_fixture_sn", "--dry-run")
    cmd = command(result)
    for value in ("retarget_backend:=agx", "hardware:=true", "source:=glove", "side:=right",
                  "active_channel:=all", "control_mode:=speed", "home_on_start:=false",
                  "arm_model:=nero", "firmware:=default", "can_channel:=can0"):
        assert value in cmd
    assert not any(arg.startswith("thumb_mode:=") for arg in cmd)
    assert "enable" not in cmd
    assert "未连接设备" in result.stdout
    assert f"config:={ROOT}/src/wuji_revo2_agx_retarget/config/revo2_control.yaml" in cmd
    assert not any("wuji_revo2_bringup/config/demo.yaml" in arg for arg in cmd)


def test_explicit_homing_and_headless_options_are_visible():
    result = run("--dry-run", "offline_fixture_sn", "--home", "--no-rviz")
    cmd = command(result)
    assert "home_on_start:=true" in cmd
    assert "rviz:=false" in cmd and "revo2_rviz:=false" in cmd
    assert "真实回零运动" in result.stdout


def test_environment_sn_can_select_a_specific_glove():
    result = run("--dry-run", GLOVE_SN="env_sn")
    cmd = command(result)
    assert "serial_number:=env_sn" in cmd


def test_environment_overrides_and_cli_sn_priority():
    result = run("cli_sn", "--dry-run", GLOVE_SN="env_sn", ARM_MODEL="piper",
                 CAN_CHANNEL="offline-test", ACTIVE_CHANNEL="thumb_tip",
                 WUJI_AGX_PYTHON="/tmp/python path/bin/python")
    cmd = command(result)
    assert "serial_number:=cli_sn" in cmd
    assert "arm_model:=piper" in cmd
    assert "can_channel:=offline-test" in cmd
    assert "active_channel:=thumb_tip" in cmd
    assert "agx_python:=/tmp/python path/bin/python" in cmd


def test_control_config_override_is_independent_of_original_backend(tmp_path):
    control = tmp_path / "agx control.yaml"
    control.write_text('/**:\n  ros__parameters:\n    velocity_kp: 12.0\n')
    result = run("--dry-run", AGX_CONTROL_CONFIG=str(control), DEMO_CONFIG="/unrelated/current.yaml")
    cmd = command(result)
    assert f"config:={control}" in cmd
    assert not any("/unrelated/current.yaml" in arg for arg in cmd)


def test_legacy_environment_requires_explicit_migration_to_avoid_losing_calibration():
    result = run("--dry-run", DEMO_CONFIG=str(ROOT / "src/wuji_revo2_bringup/config/demo.yaml"))
    assert result.returncode == 2
    assert "AGX_CONTROL_CONFIG" in result.stderr
    assert "不再使用 DEMO_CONFIG" in result.stderr


@pytest.mark.parametrize("args, env", [
    (("YOUR_GLOVE_SN", "--dry-run"), {}),
    (("bad sn", "--dry-run"), {}),
    (("one", "two", "--dry-run"), {}),
    (("one", "--unknown", "--dry-run"), {}),
    (("one", "--dry-run"), {"ACTIVE_CHANNEL": "unknown"}),
    (("one", "--dry-run"), {"CAN_CHANNEL": "../../bad"}),
    (("one", "--dry-run"), {"WUJI_AGX_PYTHON": "python3"}),
    (("one", "--dry-run"), {"DEMO_CONFIG": "/missing/config"}),
    (("one", "--dry-run"), {"AGX_CONTROL_CONFIG": "/missing/config"}),
    (("one", "--dry-run"), {"AGX_CONTROL_CONFIG": "relative.yaml"}),
])
def test_bad_parameters_are_rejected_without_launch(args, env):
    assert run(*args, **env).returncode == 2


def test_help_does_not_prompt_or_require_devices():
    result = run("--help")
    assert result.returncode == 0
    assert "不自动使能" in result.stdout
    assert "默认不要求 SN" in result.stdout
