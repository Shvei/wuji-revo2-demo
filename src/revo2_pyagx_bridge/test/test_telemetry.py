"""Read-only telemetry cannot alter the reference controller or repoll hardware."""
import json
from unittest.mock import Mock

import numpy as np
from revo2_command_model.contract import CHANNELS


def test_pd_telemetry_uses_actual_filtered_error_and_same_feedback_poll(rig):
    s=rig(control_mode='speed',home_on_start=False,channel='all',velocity_kp=10.,velocity_kd=2.)
    s.node.telemetry, s.node.pd_errors=Mock(),Mock()
    s.transport.poll=Mock(wraps=s.transport.poll)
    s.tick()
    assert s.enable(True).success
    s.fb.currents[0]=-121
    s.tick()
    data=json.loads(s.node.telemetry.publish.call_args.args[0].data)
    assert data['active_mask']==[True]*6
    assert data['armed'] and data['currents_sdk'][0]==-121 and data['motor_states']==[0]*6
    np.testing.assert_allclose(data['pd_error_rad'],s.node.pd.error)
    np.testing.assert_allclose(data['pd_error_rad'],np.array(data['pd_target_rad'])-data['pd_actual_rad'])
    assert data['last_sent_speed_sdk']==s.speeds[-1] and data['velocity_kp']==10.
    calls=s.transport.poll.call_count
    s.node.publish_observation(s.node.gate.clock())
    assert s.transport.poll.call_count==calls


def test_telemetry_publication_failure_does_not_stop_or_change_teleop(rig):
    s=rig(control_mode='speed',home_on_start=False)
    s.tick(); assert s.enable(True).success
    s.node.telemetry=Mock(); s.node.telemetry.publish.side_effect=RuntimeError('viewer unavailable')
    s.tick()
    assert s.node.gate.armed and any(s.speeds[-1])


def test_fault_telemetry_retains_exact_faulting_feedback_and_disables_pd_values(rig):
    s=rig(control_mode='speed',home_on_start=False)
    s.node.telemetry=Mock()
    s.tick(); assert s.enable(True).success; s.tick()
    s.fb.currents[2],s.fb.states[2]=-121,2
    s.tick()
    data=json.loads(s.node.telemetry.publish.call_args.args[0].data)
    assert not data['armed'] and data['currents_sdk'][2]==-121 and data['motor_states'][2]==2
    assert data['last_sent_speed_sdk']==[0]*len(CHANNELS) and data['pd_error_rad'] is None
    assert 'stalled' in data['fault']
