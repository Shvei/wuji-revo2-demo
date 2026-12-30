"""Independent AGX control profile contains no legacy retargeting parameters."""

from dataclasses import fields
from pathlib import Path

import yaml

from revo2_command_model.contract import Mapping
from revo2_pyagx_bridge.speed_control import SpeedProfile, SdkSpeedAdapter


def test_agx_control_profile_has_only_calibration_and_controller_parameters():
    path = Path(__file__).resolve().parents[1] / 'config/revo2_control.yaml'
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    speed_names = {f.name for f in fields(SpeedProfile)}
    calibration = {'open_rad', 'closed_rad', 'open_cmd', 'closed_cmd'}
    assert set(params) == speed_names | calibration | {'control_mode', 'max_units_per_s', 'sdk_speed_per_rad_s', 'max_abs_speed_sdk'}
    assert params['control_mode'] in ('speed', 'position')
    mapping = Mapping(*(params[k] for k in ('open_rad', 'closed_rad', 'open_cmd', 'closed_cmd')))
    SpeedProfile(**{name: params[name] for name in speed_names})
    SdkSpeedAdapter(mapping, params['sdk_speed_per_rad_s'], params['max_abs_speed_sdk'])
