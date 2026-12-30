import pytest

from wuji_revo2_agx_retarget.config import validate_parameter_overlay


def test_agx_overlay_accepts_only_algorithm_parameters(tmp_path):
    config = tmp_path / "agx.yaml"
    config.write_text('/**:\n  ros__parameters:\n    agx_input_scale: 1.2\n    agx_solver_backend: dogbox\n')
    assert validate_parameter_overlay(config) == str(config)


@pytest.mark.parametrize("content", [
    '/**:\n  ros__parameters:\n    closed_cmd: [100., 100., 100., 100., 100., 100.]\n',
    '/**:\n  ros__parameters:\n    control_mode: position\n',
    '/**:\n  ros__parameters:\n    side: left\n',
    '/**:\n  ros__parameters:\n    agx_nested: {input_scale: 1}\n',
    'not a parameter mapping',
    '/**: {}',
    '',
])
def test_overlay_cannot_desynchronize_bridge_calibration(tmp_path, content):
    config = tmp_path / "bad.yaml"
    config.write_text(content)
    with pytest.raises(ValueError):
        validate_parameter_overlay(config)


def test_missing_overlay_is_actionable(tmp_path):
    with pytest.raises(ValueError, match="Cannot read AGX"):
        validate_parameter_overlay(tmp_path / "missing.yaml")
