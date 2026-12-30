"""Keep AGX-only overlays from silently changing retarget/bridge calibration."""

from pathlib import Path

import yaml


def validate_parameter_overlay(path):
    try:
        with Path(path).open() as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"Cannot read AGX parameter overlay: {path}") from exc
    if not isinstance(document, dict) or not document:
        raise ValueError("AGX overlay must be a ROS parameter YAML mapping")
    for node, settings in document.items():
        if not isinstance(settings, dict) or not isinstance(settings.get("ros__parameters"), dict):
            raise ValueError(f"AGX overlay node {node!r} must contain ros__parameters")
        for name, value in settings["ros__parameters"].items():
            if not isinstance(name, str) or not name.startswith("agx_") or isinstance(value, dict):
                raise ValueError(
                    "agx_config may contain only flat agx_* parameters; "
                    "put shared travel/control calibration in config so the bridge receives it too"
                )
    return str(Path(path))
