"""Offline CLI reads synthetic SQLite messages, writes a copy, never opens a bus."""
from pathlib import Path
import runpy
import sqlite3
import subprocess

import numpy as np
from rclpy.serialization import serialize_message
import yaml

from wuji_revo2_bringup.mock_glove import messages
from builtin_interfaces.msg import Time

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / 'scripts/calibrate_thumb.py'
read_thumb_bag = runpy.run_path(str(SCRIPT))['read_thumb_bag']


def make_bag(tmp_path):
    bag = tmp_path / 'recording'
    bag.mkdir()
    with sqlite3.connect(bag / 'bag_0.db3') as db:
        db.executescript('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT);'
                         'CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB);')
        db.execute('INSERT INTO topics VALUES(1,?,?)', ('/glove/joint_angles', 'wuji_msgs/msg/HandJointAngles'))
        db.execute('INSERT INTO topics VALUES(2,?,?)', ('/other', 'std_msgs/msg/Empty'))
        db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(2,1000000000,?)', (b'',))
        for i, phase in enumerate([.1, .8, 1.5, 2.5]):
            _, angles = messages('right', Time(sec=3 + 2 * i), phase)
            blob = serialize_message(angles)
            db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(1,?,?)', ((3 + 2 * i) * 10**9, blob))
            if i == 0:
                db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(1,?,?)', ((3 + 2 * i) * 10**9 + 1, blob))
    return bag


def test_read_bag_uses_whole_bag_origin_and_deduplicates_source_stamp(tmp_path):
    bag = make_bag(tmp_path)
    times, angles = read_thumb_bag(bag, '/glove/joint_angles', 'right', .1)
    np.testing.assert_array_equal(times, [2., 4., 6., 8.])
    assert angles.shape == (4, 5)


def command(bag, config, output):
    return ['/usr/bin/python3', str(SCRIPT), str(bag), '--config', str(config),
            '--open', '2', '3', '--rotate', '4', '5', '--pinch', '6', '7', '--flex', '8', '9',
            '--reference-anchors', '--output', str(output)]


def test_cli_keeps_original_config_and_all_speed_parameters_and_refuses_overwrite(tmp_path):
    bag = make_bag(tmp_path)
    config = tmp_path / 'demo.yaml'
    original = (ROOT / 'src/wuji_revo2_bringup/config/demo.yaml').read_bytes()
    config.write_bytes(original)
    output = tmp_path / 'new.yaml'
    result = subprocess.run(command(bag, config, output), capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert config.read_bytes() == original
    saved = yaml.safe_load(output.read_text())['/**']['ros__parameters']
    prior = yaml.safe_load(original)['/**']['ros__parameters']
    changed = {'thumb_mode', 'thumb_mcp_scale', 'thumb_mcp_offset_deg', 'thumb_cmp_scale', 'thumb_cmp_offset_deg'}
    assert all(saved[k] == v for k, v in prior.items() if k not in changed)
    assert output.with_suffix('.json').exists()
    saved_bytes = output.read_bytes()
    again = subprocess.run(command(bag, config, output), capture_output=True, text=True, timeout=10)
    assert again.returncode != 0 and output.read_bytes() == saved_bytes


def test_invalid_intervals_generate_no_config_and_never_modify_source(tmp_path):
    bag = make_bag(tmp_path)
    config = tmp_path / 'demo.yaml'
    config.write_text('/**:\n  ros__parameters:\n    velocity_kd: 0.0\n')
    original = config.read_bytes()
    output = tmp_path / 'bad.yaml'
    args = command(bag, config, output)
    args[args.index('--pinch') + 1] = '3'
    result = subprocess.run(args, capture_output=True, text=True, timeout=10)
    assert result.returncode != 0 and not output.exists()
    assert config.read_bytes() == original
