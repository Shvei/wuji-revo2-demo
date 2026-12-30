"""Live ROS tuning exercises the same services as rqt, with a fake hand only."""
from dataclasses import fields

import numpy as np
import pytest
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from revo2_pyagx_bridge.speed_control import SpeedProfile


def parameters(**changes):
    return [Parameter(k, value=v) for k, v in changes.items()]


def test_rqt_set_service_reaches_next_speed_write_without_reenable(rig):
    s = rig(control_mode='speed', home_on_start=False)
    n = s.node
    for timer in n.timers:
        timer.cancel()  # use only the deterministic control ticks below
    for key in [f.name for f in fields(SpeedProfile)] + ['sdk_speed_per_rad_s', 'max_abs_speed_sdk']:
        assert not n.describe_parameter(key).read_only
    assert n.describe_parameter('max_abs_speed_sdk').integer_range[0].to_value == 100
    assert not n.describe_parameter('velocity_kp').floating_point_range  # no invented upper cap
    s.target[2] *= 8 / 30
    s.tick()
    assert s.enable(True).success
    s.tick()
    assert s.speeds[-1][2] == 5
    old_target, old_derivative = n.pd.target.copy(), n.pd.derivative.copy()

    client = n.create_client(SetParameters, n.get_fully_qualified_name() + '/set_parameters')
    assert client.wait_for_service(timeout_sec=3.)
    future = client.call_async(SetParameters.Request(parameters=[Parameter('velocity_kp', value=4.8).to_parameter_msg()]))
    rclpy.spin_until_future_complete(n, future, timeout_sec=3.)
    assert future.done() and future.result().results[0].successful
    assert n.get_parameter('velocity_kp').value == 4.8 and len(s.speeds) == 1
    s.tick(glove=False)
    assert s.speeds[-1] == [0, 0, 9, 0, 0, 0] and n.gate.armed
    np.testing.assert_allclose(n.pd.target, old_target)
    np.testing.assert_allclose(n.pd.derivative, .75 * old_derivative)  # no artificial new D kick

    assert n.set_parameters_atomically(parameters(sdk_speed_per_rad_s=40., max_abs_speed_sdk=12)).successful
    s.tick(glove=False)
    assert s.speeds[-1][2] == 12
    assert n.set_parameters_atomically(parameters(velocity_max=.05, velocity_slew_rate=.0001)).successful
    s.tick(glove=False)
    assert s.speeds[-1][2] == 2  # shrinking the cap takes effect without waiting for the slew to decay


@pytest.mark.parametrize('bad', [dict(velocity_kd=float('nan')), dict(sdk_speed_per_rad_s=0.),
                                 dict(max_abs_speed_sdk=101), dict(derivative_alpha=1.2),
                                 dict(can_channel='other'), dict(max_units_per_s=-1.)])
def test_rejected_batch_has_no_partial_controller_effect(rig, bad):
    s = rig(control_mode='speed', home_on_start=False)
    n = s.node
    assert n.set_parameters_atomically(parameters(velocity_kp=7.)).successful
    result = n.set_parameters_atomically(parameters(velocity_kp=13., **bad))
    assert not result.successful and result.reason
    s.tick()
    assert n.pd.p.velocity_kp == n.get_parameter('velocity_kp').value == 7.
    assert not n.gate.armed and not s.speeds and not s.sent


def test_position_mode_rate_updates_without_changing_a_home_already_in_motion(rig):
    s = rig(control_mode='position', home_on_start=True)
    n = s.node
    assert not n.has_parameter('velocity_kp')
    assert n.set_parameters_atomically(parameters(max_units_per_s=10.)).successful
    s.tick()
    assert n.home.phase == 'moving' and n.home.rate == 10.
    assert n.set_parameters_atomically(parameters(max_units_per_s=40.)).successful
    s.tick()
    assert n.gate.rate == 40. and n.home.rate == 10.
    for key in ['side', 'control_mode', 'open_rad', 'closed_cmd', 'active_channel', 'allow_hardware',
                'max_abs_current_sdk', 'can_channel', 'home_on_start', 'use_sim_time']:
        assert n.describe_parameter(key).read_only


def test_live_kd_and_reference_filter_normalization(rig):
    s = rig(control_mode='speed', home_on_start=False, velocity_kp=0., velocity_kd=0.)
    s.target[2] *= 8 / 30
    s.tick()
    assert s.enable(True).success
    s.tick()
    assert not any(s.speeds[-1])
    # As in the reference, increasing normal alpha also sets a floor on effective fast alpha.
    n = s.node
    assert n.set_parameters_atomically(parameters(velocity_kd=1., target_filter_alpha=1.)).successful
    s.tick(glove=False)
    assert s.speeds[-1][2] > 0 and n.pd.p.target_filter_fast_alpha == 1.
