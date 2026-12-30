"""Offline shell checks: a fake ros2 executable records arguments, never opens CAN."""

import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / 'scripts/start_right_revo2.sh'


@pytest.fixture
def launcher(tmp_path):
    # Copy the script to a fake workspace so its last sourced setup places our
    # fake ros2 first on PATH. Never source the real workspace or execute launch.
    root = tmp_path / 'workspace with spaces'
    script = root / 'scripts/start_right_revo2.sh'
    script.parent.mkdir(parents=True)
    shutil.copy2(SCRIPT, script)
    config = root / 'src/wuji_revo2_bringup/config/demo.yaml'
    config.parent.mkdir(parents=True)
    config.write_text('/**:\n  ros__parameters:\n    thumb_mode: joint_thumb\n')
    fake_bin = root / 'fake_bin'
    fake_bin.mkdir()
    fake_ros2 = fake_bin / 'ros2'
    fake_ros2.write_text('''#!/usr/bin/python3
import json, os, pathlib, sys
pathlib.Path(os.environ['CAPTURE_JSON']).write_text(json.dumps({
    'argv': sys.argv[1:], 'cwd': os.getcwd(),
    'domain': os.environ.get('ROS_DOMAIN_ID'),
}))
sys.exit(int(os.environ.get('FAKE_ROS2_EXIT', '0')))
''')
    fake_ros2.chmod(0o755)
    setup = root / 'install/local_setup.bash'
    setup.parent.mkdir()
    setup.write_text(f'export PATH={shlex.quote(str(fake_bin))}:"$PATH"\n')
    capture = tmp_path / 'argv.json'
    env = os.environ.copy()
    for key in ('GLOVE_SN', 'ARM_MODEL', 'FIRMWARE', 'CAN_CHANNEL', 'DEMO_CONFIG', 'BASH_ENV'):
        env.pop(key, None)
    env.update(CAPTURE_JSON=str(capture), ROS_DOMAIN_ID='157', ROS_LOCALHOST_ONLY='1')

    def run(*args, input='', overrides=None):
        result = subprocess.run([str(script), *args], input=input, text=True,
                                capture_output=True, env=env | (overrides or {}),
                                cwd=tmp_path, timeout=10)
        data = json.loads(capture.read_text()) if capture.exists() else None
        return result, data

    return root, run


@pytest.mark.parametrize('source', ['argument', 'environment', 'prompt'])
def test_right_all_speed_homing_and_combined_rviz_arguments(launcher, source):
    root, run = launcher
    sn = 'MOCK-RIGHT-SN'
    args = (sn,) if source == 'argument' else ()
    overrides = {'GLOVE_SN': sn} if source == 'environment' else None
    result, data = run(*args, overrides=overrides, input=sn + '\n' if source == 'prompt' else '')
    assert result.returncode == 0, result.stderr
    assert data['argv'] == [
        'launch', 'wuji_revo2_bringup', 'teleop.launch.py',
        'source:=glove', 'side:=right', f'serial_number:={sn}',
        'hardware:=true', 'arm_model:=nero', 'firmware:=default', 'can_channel:=can0',
        'glove_ns:=glove', 'active_channel:=all', 'control_mode:=speed', 'home_on_start:=true',
        'rviz:=true', 'revo2_rviz:=true', f'config:={root}/src/wuji_revo2_bringup/config/demo.yaml',
    ]
    assert data['cwd'] == str(root)
    assert data['domain'] == '157'
    assert '回零' in result.stdout and 'bridge/enable' in result.stdout
    assert not any(arg.startswith('thumb_mode:=') for arg in data['argv'])


def test_argument_precedes_environment_and_hardware_options_preserve_quoting(launcher):
    root, run = launcher
    config = root / 'custom config.yaml'
    config.write_text('/**:\n  ros__parameters: {}\n')
    result, data = run('MOCK-CLI-SN', overrides={
        'GLOVE_SN': 'MOCK-ENV-SN', 'ARM_MODEL': 'piper', 'FIRMWARE': 'fixture-firmware',
        'CAN_CHANNEL': 'offline_fixture', 'DEMO_CONFIG': str(config),
    })
    assert result.returncode == 0, result.stderr
    for arg in ('serial_number:=MOCK-CLI-SN', 'arm_model:=piper', 'firmware:=fixture-firmware',
                'can_channel:=offline_fixture', f'config:={config}'):
        assert arg in data['argv']
    assert 'serial_number:=MOCK-ENV-SN' not in data['argv']


@pytest.mark.parametrize('args,input,overrides,code', [
    (('--help',), '', None, 0),
    (('--unknown',), '', None, 2),
    (('MOCK-SN', 'extra'), '', None, 2),
    ((), '', None, 2),
    ((), '\n', None, 2),
    (('MOCK-SN',), '', {'DEMO_CONFIG': '/offline/nonexistent.yaml'}, 1),
])
def test_help_and_invalid_input_never_execute_launch(launcher, args, input, overrides, code):
    _, run = launcher
    result, data = run(*args, input=input, overrides=overrides)
    assert result.returncode == code
    assert data is None


def test_launch_exit_code_is_preserved(launcher):
    _, run = launcher
    result, data = run('MOCK-SN', overrides={'FAKE_ROS2_EXIT': '7'})
    assert result.returncode == 7
    assert data is not None


def test_editable_default_serial_supports_no_argument_start(launcher):
    root, run = launcher
    script = root / 'scripts/start_right_revo2.sh'
    text = script.read_text()
    assert text.count('DEFAULT_GLOVE_SN=""') == 1
    script.write_text(text.replace('DEFAULT_GLOVE_SN=""', 'DEFAULT_GLOVE_SN="MOCK-SAVED-SN"'))
    result, data = run()
    assert result.returncode == 0, result.stderr
    assert 'serial_number:=MOCK-SAVED-SN' in data['argv']


def test_missing_build_does_not_launch_but_help_remains_available(launcher):
    root, run = launcher
    (root / 'install/local_setup.bash').unlink()
    result, data = run('MOCK-SN')
    assert result.returncode == 1 and data is None
    assert 'scripts/build.sh' in result.stderr
    result, data = run('--help')
    assert result.returncode == 0 and data is None
