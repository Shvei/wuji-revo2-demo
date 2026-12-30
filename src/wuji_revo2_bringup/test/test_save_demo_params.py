"""Persistence is explicit and leaves the rest of the operator's wildcard YAML intact."""
from pathlib import Path
import runpy

import pytest
import yaml

SCRIPT = Path(__file__).resolve().parents[3] / 'scripts/save_demo_params.py'
update_yaml = runpy.run_path(str(SCRIPT))['update_yaml']
EXAMPLE = '''/**:
  ros__parameters:
    # 保留注释、顺序和没改的数值格式
    velocity_kp:  10.0  # Kp
    velocity_kd: 2.00
    four_zero_rad: [0.0, 0.0] # 偏移
/other:
  ros__parameters:
    velocity_kp: 0.80
'''


def test_merge_edits_only_the_requested_literals_and_is_idempotent():
    changes = dict(velocity_kp=.00001, four_zero_rad=[.5, -.5])
    merged = update_yaml(EXAMPLE, changes)
    assert merged == EXAMPLE.replace(' 10.0 ', ' 1.0e-05 ').replace('[0.0, 0.0]', '[0.5, -0.5]')
    assert update_yaml(merged, changes) == merged
    assert yaml.safe_load(merged)['/**']['ros__parameters']['velocity_kp'] == .00001


@pytest.mark.parametrize('changes', [dict(missing=3.), dict(velocity_kd=None), dict(velocity_kp=True)])
def test_merge_requires_existing_parameter_and_matching_type(changes):
    with pytest.raises(ValueError):
        update_yaml(EXAMPLE, changes)


@pytest.mark.parametrize("legacy_mode", ["revo2_legacy", "revo3_thumb"])
def test_thumb_mode_string_persistence_keeps_comments_and_yaml_string_type(legacy_mode):
    text = EXAMPLE.replace('    four_zero_rad:', '    thumb_mode: joint_thumb # 算法模式\n    four_zero_rad:')
    result = update_yaml(text, {'thumb_mode': legacy_mode})
    assert result == text.replace('joint_thumb #', f'{legacy_mode} #')
    quoted = update_yaml(text, {'thumb_mode': 'on'})
    assert yaml.safe_load(quoted)['/**']['ros__parameters']['thumb_mode'] == 'on'
    with pytest.raises(ValueError):
        update_yaml(text, {'thumb_mode': 'line1\nline2'})


@pytest.mark.parametrize('backend,names,suffix', [
    ('current', ['velocity_kp'], 'wuji_revo2_bringup/config/demo.yaml'),
    ('agx', ['velocity_kp'], 'wuji_revo2_agx_retarget/config/revo2_control.yaml'),
    ('agx', ['agx_input_scale'], 'wuji_revo2_agx_retarget/config/agx.yaml'),
])
def test_backend_specific_default_save_files(backend, names, suffix):
    choose = runpy.run_path(str(SCRIPT))['default_file']
    assert str(choose(backend, names)).endswith(suffix)


def test_mixed_agx_algorithm_and_control_parameters_do_not_select_one_default_file():
    choose = runpy.run_path(str(SCRIPT))['default_file']
    with pytest.raises(ValueError, match='分两次保存'):
        choose('agx', ['agx_input_scale', 'velocity_kp'])


@pytest.mark.parametrize('backend,name,expected', [
    ('current', 'velocity_kp', 'DEFAULT_FILE'),
    ('agx', 'velocity_kp', 'AGX_CONTROL_FILE'),
    ('agx', 'agx_input_scale', 'AGX_ALGORITHM_FILE'),
])
def test_backend_save_edits_only_its_file_without_real_ros_services(tmp_path, monkeypatch, backend, name, expected):
    module = runpy.run_path(str(SCRIPT))
    main = module['main']
    paths = {}
    for key in ('DEFAULT_FILE', 'AGX_CONTROL_FILE', 'AGX_ALGORITHM_FILE'):
        path = tmp_path / f'{key}.yaml'
        path.write_text('/**:\n  ros__parameters:\n    velocity_kp: 10.0 # control\n    agx_input_scale: 1.0 # algorithm\n')
        paths[key] = path
        monkeypatch.setitem(main.__globals__, key, path)
    monkeypatch.setitem(main.__globals__, 'read_params', lambda node, names: {n: 2.0 for n in names})
    before = {key: path.read_text() for key, path in paths.items()}
    main(['/offline/node', name, '--backend', backend])
    for key, path in paths.items():
        assert (path.read_text() != before[key]) == (key == expected)
