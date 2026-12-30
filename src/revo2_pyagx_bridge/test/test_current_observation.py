"""Reference-compatible current observation with fake transport only; no real CAN."""

from unittest.mock import Mock

import pytest
from rclpy.parameter import Parameter
from revo2_pyagx_bridge.bridge_node import Bridge


def test_legacy_current_settings_are_explicitly_ignored(rig, monkeypatch):
    log = Mock()
    monkeypatch.setattr(Bridge, 'get_logger', lambda _: log)
    s = rig(control_mode='speed', home_on_start=False, max_abs_current_sdk=150,
            effective_max_abs_current_sdk=1)
    node = s.node
    for name, value in [('max_abs_current_sdk', 150), ('effective_max_abs_current_sdk', 1)]:
        assert node.get_parameter(name).value == value  # legacy input, not an effective threshold
        assert node.describe_parameter(name).read_only
        assert not node.set_parameters([Parameter(name, value=100)])[0].successful
        assert any(f'{name}={value} is deprecated and ignored' in c.args[0]
                   for c in log.warning.call_args_list)
    assert not hasattr(node.hand, 'max_abs_current_sdk')
    assert 'no demo software current trip' in log.info.call_args.args[0]
    assert not node.gate.armed and not s.speeds and not s.sent


@pytest.mark.parametrize('mode', ['position', 'speed'])
@pytest.mark.parametrize('channel', ['all', 'index_finger'])
@pytest.mark.parametrize('index', range(6))
@pytest.mark.parametrize('current', [-128, -121, 115, 127])
def test_high_signed_current_does_not_reject_enable_or_stop_teleop(rig, mode, channel, index, current):
    # The old threshold of 1 would trip for every test value. It is now ignored.
    s = rig(channel=channel, control_mode=mode, home_on_start=False, max_abs_current_sdk=1)
    s.fb.currents[index] = current
    s.tick()
    assert s.enable(True).success
    s.tick()
    writes = s.speeds if mode == 'speed' else s.sent
    assert writes and s.node.gate.armed
    count = len(writes)
    s.fb.states[index] = 1  # ordinary running state, not a fault
    for _ in range(3):
        s.tick()
        assert s.node.gate.armed and s.fb.currents[index] == current
    assert len(writes) > count
    if mode == 'speed':
        assert all(any(cmd) for cmd in writes)  # no current-triggered zero-speed stop
    else:
        assert not s.speeds


@pytest.mark.parametrize('mode', ['position', 'speed'])
def test_current_magnitude_does_not_abort_startup_homing(rig, mode):
    s = rig(channel='all', control_mode=mode, home_on_start=True)
    currents = [-128, 127, -121, 115, -100, 100]
    s.fb.currents[:] = currents
    while s.node.home.pending and s.time < 3:
        s.tick()
    assert s.node.home.phase == 'done'
    assert s.fb.positions == [0]*6 and s.fb.currents == currents
    assert s.sent and not s.speeds and not s.node.gate.armed  # homing never auto-enables teleop
    s.tick()
    assert s.enable(True).success


@pytest.mark.parametrize('mode', ['position', 'speed'])
@pytest.mark.parametrize('index', range(6))
def test_motor_state_fault_still_stops_even_with_high_current(rig, mode, index):
    s = rig(channel='all', control_mode=mode, home_on_start=False)
    s.tick()
    assert s.enable(True).success
    s.tick()
    s.fb.currents[index], s.fb.states[index] = -121, 2
    s.tick()
    assert not s.node.gate.armed
    if mode == 'speed':
        assert s.speeds[-1] == [0]*6
    counts = len(s.sent), len(s.speeds)
    s.fb.states[index] = 0
    s.tick()
    assert not s.node.gate.armed and (len(s.sent), len(s.speeds)) == counts
