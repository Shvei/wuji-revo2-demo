"""Offline checks for the signed-speed loop, mode isolation and stopping behavior."""

import json
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
from revo2_pyagx_bridge.agx_backend import PyAgxArmBackend
from revo2_command_model.contract import Mapping
from revo2_pyagx_bridge.speed_control import AngularSpeedPD, SdkSpeedAdapter, SpeedProfile
from sensor_msgs.msg import JointState


def test_angular_output_matches_upstream_split_python_controller():
    oracle = json.loads((Path(__file__).parent / 'data/speed_reference.json').read_text())
    for trace in oracle['traces']:
        pd = AngularSpeedPD(SpeedProfile(**trace['overrides']))
        for _ in range(2):  # re-enabling must discard previous filter, slew and D history
            pd.reset()
            for i, ((target, actual), expected) in enumerate(zip(oracle['frames_rad'], trace['commands_rad_s'])):
                out = pd.step(np.array(target), np.array(actual), 10. + i*.01)
                np.testing.assert_allclose(out, expected, rtol=0, atol=1e-12)


def test_pd_uses_elapsed_time_for_fresh_inputs_after_a_delay():
    pd = AngularSpeedPD(SpeedProfile(velocity_kp=0., velocity_kd=1., derivative_alpha=1.,
                                     target_filter_alpha=1., target_filter_fast_alpha=.5))
    actual = np.zeros(6)
    pd.step(actual, actual, 1.)
    target = np.array([0., 0., .2, 0., 0., 0.])
    # As upstream: fast alpha is at least alpha, and D uses the full elapsed 0.5 s.
    np.testing.assert_allclose(pd.step(target, actual, 1.5), [0., 0., .4, 0., 0., 0.])


@pytest.mark.parametrize('field,bad', [('velocity_kp', float('nan')), ('velocity_deadband', float('inf'))])
def test_invalid_profile_parameter(field, bad):
    with pytest.raises(ValueError):
        SpeedProfile(**{field: bad})


def test_sdk_adapter_respects_sign_frozen_channels_limits_and_mask():
    m = Mapping([0.]*6, [1.]*6, [0, 30, 0, 12, 0, 0], [30, 0, 30, 12, 30, 30])
    adapter = SdkSpeedAdapter(m, 20., 10)
    pos = np.array([30, 15, 10, 12, 15, 0])
    np.testing.assert_allclose(adapter.angles(pos), [1., .5, 1/3, 0., .5, 0.])
    assert adapter.speeds(np.array([1., 1., .25, 1., .5, -1.]), pos,
                          np.array([True]*4+[False, True])) == [0, -10, 5, 0, 0, 0]
    for scale, cap in [(0., 10), (float('nan'), 10), (20., 0), (20., True), (20., 101)]:
        with pytest.raises(ValueError):
            SdkSpeedAdapter(m, scale, cap)


@pytest.mark.parametrize('speeds', [[0]*5, [0]*5+[True], [-101]*6, [101]*6, [1.1]*6])
def test_invalid_speed_never_reaches_sdk(speeds):
    backend = object.__new__(PyAgxArmBackend)
    backend.hand = Mock()
    with pytest.raises(ValueError, match='six integer speeds'):
        backend.send_speed(speeds)
    backend.hand.speed_ctrl.assert_not_called()


def moving(rig):
    s = rig(control_mode='speed', home_on_start=False)
    s.target[2] *= 8 / 30  # aim at SDK position 8, two units above the measured 6
    s.node.sent = Mock()
    s.node.sent_speed = Mock()
    s.tick()
    assert s.enable(True).success
    s.node.tick()  # pre-enable target is not replayed
    assert not s.sent and not s.speeds
    s.tick()  # 2/30 of the calibrated index travel -> +5 integer SDK speed
    assert s.speeds == [[0, 0, 5, 0, 0, 0]]
    assert list(s.node.sent_speed.publish.call_args.args[0].data) == s.speeds[-1]
    s.node.sent.publish.assert_not_called()
    return s


def test_new_feedback_changes_speed_without_new_glove_frame(rig):
    s = moving(rig)
    s.fb.positions[2] = 8
    s.tick(glove=False)
    assert s.speeds[-1] == [0]*6  # at reference: do not keep the previous velocity
    s.fb.positions[2] = 10
    s.tick(glove=False)
    assert s.speeds[-1] == [0, 0, -7, 0, 0, 0] and not s.sent  # extension gain 1.5


@pytest.mark.parametrize('mode', ['speed', 'position'])
def test_large_position_error_drives_speed_but_position_command_lag_trips(rig, mode):
    s = rig(control_mode=mode, home_on_start=False, max_units_per_s=40.)
    s.track = False  # healthy feedback stays at 6 while the glove requests 30
    s.tick()
    assert s.enable(True).success
    for _ in range(8):
        s.tick()
    if mode == 'speed':
        assert s.node.get_parameter('max_abs_speed_sdk').value == 100
        # Angular slew: 1, 2, then velocity_max rad/s; SDK scale is 20.
        assert s.speeds == [[0, 0, v, 0, 0, 0] for v in [20, 40] + [42] * 6]
        s.fb.positions[2] = 18  # also more than 5 from the initial position, still 12 short of target
        s.tick(glove=False)
        assert s.speeds[-1] == [0, 0, 28, 0, 0, 0] and s.node.gate.armed and not s.sent
    else:
        assert [cmd[2] for cmd in s.sent] == [8, 10, 12]
        assert not s.node.gate.armed and not s.speeds


@pytest.mark.parametrize('fault', ['stall', 'invalid current feedback', 'feedback lost', 'stale target',
                                   'invalid target', 'input fault', 'range', 'disable'])
def test_failure_sends_zero_once_and_latches_motion_off(rig, fault):
    s = moving(rig)
    if fault == 'stall': s.fb.states[4] = 2  # inactive motors are protected too
    if fault == 'invalid current feedback': s.fb.currents[0] = float('nan')
    if fault == 'feedback lost': s.available = False
    if fault == 'stale target': s.tick(.31, glove=False)
    if fault == 'invalid target': s.node.on_target(JointState())  # Gate.receive disarms internally
    if fault == 'input fault': s.node.trip('Wuji input fault')
    if fault == 'range': s.fb.positions[2] = 40
    if fault == 'disable': assert s.enable(False).success
    s.tick()
    assert not s.node.gate.armed and s.speeds == [[0, 0, 5, 0, 0, 0], [0]*6]
    s.available, s.fb.currents, s.fb.states, s.fb.positions[2] = True, [0]*6, [0]*6, 6
    s.tick()
    assert not s.sent and len(s.speeds) == 2
    assert s.enable(True).success
    s.node.tick()
    assert len(s.speeds) == 2  # recovery still needs a NEW post-enable target


def test_speed_snapshot_is_pre_stop_and_identifies_units(rig, monkeypatch):
    s = moving(rig)
    log = Mock()
    monkeypatch.setattr(s.node, 'get_logger', lambda: log)
    s.fb.states[2] = 2
    s.tick()
    assert 'last_sent_speed=5 position=6' in log.error.call_args.args[0]
    assert s.speeds[-1] == [0]*6


def test_failed_speed_write_stops_and_failed_stop_blocks_reenable(rig):
    s = moving(rig)
    attempts = []

    def fail(cmd):
        attempts.append(cmd)
        raise OSError('bus unavailable')

    s.transport.send_speed = fail
    s.tick()
    assert any(attempts[0]) and attempts[1] == [0]*6 and not s.node.gate.armed
    s.tick()
    assert not s.enable(True).success and len(attempts) == 2
    assert not s.enable(False).success and attempts[-1] == [0]*6
    s.transport.send_speed = s.speeds.append
    assert s.enable(False).success and s.speeds[-1] == [0]*6


def test_shutdown_attempts_zero_before_disconnect(rig):
    s = moving(rig)
    s.transport.close = lambda: s.speeds.append('closed')
    s.destroy()
    assert s.speeds[-2:] == [[0]*6, 'closed']


def test_speed_start_requires_idle_and_never_commands_while_disabled(rig):
    s = rig(control_mode='speed', home_on_start=False)
    s.fb.states[0] = 1
    s.tick()
    assert not s.enable(True).success and s.enable(False).success
    s.destroy()
    assert not s.sent and not s.speeds


def test_opt_in_home_is_position_only_before_speed_teleop(rig):
    s = rig(control_mode='speed')
    while s.node.home.pending and s.time < 3:
        s.tick()
    assert s.node.home.phase == 'done' and s.sent and not s.speeds and not s.node.gate.armed
    positions = s.sent.copy()
    s.tick()
    assert s.enable(True).success
    s.tick(); s.tick()
    assert s.speeds[-1][2] > 0 and s.sent == positions


def test_reversed_calibration_changes_speed_sign(rig):
    s = rig(control_mode='speed', home_on_start=False, open_cmd=[30.]*6,
            closed_cmd=[0.]*6)
    s.tick()
    assert s.enable(True).success
    s.tick()
    assert s.speeds == [[0, 0, -14, 0, 0, 0]] and not s.sent


def test_fast_pd_updates_do_not_raise_can_rate_and_fault_immediately_stops(rig):
    s = moving(rig)
    for _ in range(4):
        s.tick(.01, glove=False)
    assert len(s.speeds) == 1 and s.node.pd.last_time == s.node.gate.clock()
    s.tick(.01, glove=False)
    assert len(s.speeds) == 2 and s.speeds[-1][2] > 0
    s.fb.states[2] = 2
    s.tick(.01, glove=False)  # a safety zero does not wait for the next bus slot
    assert len(s.speeds) == 3 and s.speeds[-1] == [0]*6 and not s.node.gate.armed
