"""启动自动遥操与故障锁存测试，所有硬件接口均为假对象。"""

import json
from unittest.mock import Mock

import pytest


def running_auto(rig, mode):
    state = rig("all", control_mode=mode, home_on_start=False, auto_enable=True)
    state.tick()
    assert state.node.gate.armed
    assert not state.sent and not state.speeds
    state.tick()
    assert state.sent or state.speeds
    return state


@pytest.mark.parametrize("mode", ["position", "speed"])
@pytest.mark.parametrize("side", ["left", "right"])
def test_auto_enable_follows_both_hands_without_service_and_excludes_cached_target(rig, mode, side):
    state = rig("all", control_mode=mode, side=side, home_on_start=False, auto_enable=True)
    state.fb.side = side
    measured = state.fb.positions.copy()
    state.tick()
    assert state.node.gate.armed and not state.node.auto_enable_pending
    assert not state.sent and not state.speeds
    assert list(state.node.gate.applied) == measured
    state.node.tick()
    assert not state.sent and not state.speeds
    state.tick()
    if mode == "speed":
        assert any(state.speeds[-1]) and not state.sent
    else:
        assert state.sent and not state.speeds


@pytest.mark.parametrize("mode", ["position", "speed"])
def test_bridge_default_still_requires_manual_enable(rig, mode):
    state = rig(control_mode=mode, home_on_start=False)
    assert state.node.get_parameter("auto_enable").value is False
    assert state.node.describe_parameter("auto_enable").read_only
    state.tick()
    state.tick()
    assert not state.node.gate.armed and not state.node.auto_enable_pending
    assert not state.sent and not state.speeds


@pytest.mark.parametrize("mode", ["position", "speed"])
def test_auto_enable_waits_for_initial_feedback_without_commands(rig, mode):
    state = rig(control_mode=mode, home_on_start=False, auto_enable=True)
    state.available = False
    state.tick()
    assert state.node.auto_enable_pending and not state.node.gate.armed
    assert not state.sent and not state.speeds
    state.available = True
    state.tick()
    assert state.node.gate.armed and not state.sent and not state.speeds
    state.tick()
    assert state.sent or state.speeds


@pytest.mark.parametrize("mode", ["position", "speed"])
def test_auto_enable_waits_for_first_glove_target(rig, mode):
    state = rig(control_mode=mode, home_on_start=False, auto_enable=True)
    state.tick(glove=False)
    assert state.node.auto_enable_pending and not state.node.gate.armed
    assert not state.sent and not state.speeds
    state.tick()
    assert state.node.gate.armed and not state.sent and not state.speeds


@pytest.mark.parametrize("mode", ["position", "speed"])
def test_startup_does_not_enable_from_a_stale_cached_target(rig, mode):
    state = rig(control_mode=mode, home_on_start=False, auto_enable=True)
    state.available = False
    state.tick()
    state.available = True
    state.tick(0.31, glove=False)
    assert state.node.auto_enable_pending and not state.node.gate.armed
    assert not state.sent and not state.speeds
    state.tick()
    assert state.node.gate.armed and not state.sent and not state.speeds


@pytest.mark.parametrize("mode", ["position", "speed"])
def test_operator_can_cancel_auto_enable_before_first_input(rig, mode):
    state = rig(control_mode=mode, home_on_start=False, auto_enable=True)
    assert state.enable(False).success
    state.tick()
    state.tick()
    assert not state.node.auto_enable_pending and not state.node.gate.armed
    assert not state.sent and not state.speeds


@pytest.mark.parametrize("mode", ["position", "speed"])
@pytest.mark.parametrize("fault", ["feedback", "stall", "range", "stale target", "input fault", "disable"])
def test_fault_or_disable_never_automatically_reenables(rig, mode, fault):
    state = running_auto(rig, mode)
    if fault == "feedback":
        state.available = False
        state.tick()
    elif fault == "stall":
        state.fb.states[2] = 2
        state.tick()
    elif fault == "range":
        state.fb.positions[2] = 35
        state.tick()
    elif fault == "stale target":
        state.tick(0.31, glove=False)
    elif fault == "input fault":
        state.node.trip("Wuji input fault")
    else:
        assert state.enable(False).success
    assert not state.node.gate.armed and not state.node.auto_enable_pending
    if mode == "speed":
        assert state.speeds[-1] == [0] * 6
    previous_sent, previous_speeds = len(state.sent), len(state.speeds)
    state.available = True
    state.fb.states = [0] * 6
    state.fb.positions = [7, 8, 6, 9, 10, 11]
    state.tick()
    state.tick()
    assert not state.node.gate.armed
    assert len(state.sent) == previous_sent and len(state.speeds) == previous_speeds
    assert state.enable(True).success
    state.tick()
    assert state.node.gate.armed


@pytest.mark.parametrize("mode", ["position", "speed"])
@pytest.mark.parametrize("fault", ["stall", "range", "wrong side"])
def test_invalid_startup_feedback_cancels_auto_enable(rig, mode, fault):
    state = rig(control_mode=mode, home_on_start=False, auto_enable=True)
    if fault == "stall":
        state.fb.states[2] = 2
    elif fault == "range":
        state.fb.positions[2] = 35
    else:
        state.fb.side = "left"
    state.tick()
    assert not state.node.auto_enable_pending and not state.node.gate.armed
    assert state.node.last_fault and not state.sent and not state.speeds
    state.fb.states = [0] * 6
    state.fb.positions = [7, 8, 6, 9, 10, 11]
    state.fb.side = "right"
    state.tick()
    assert not state.node.gate.armed and not state.sent and not state.speeds


def test_speed_auto_enable_does_not_take_over_already_moving_motors(rig):
    state = rig(control_mode="speed", home_on_start=False, auto_enable=True)
    state.fb.states[2] = 1
    state.tick()
    assert not state.node.gate.armed and not state.node.auto_enable_pending
    assert "idle" in state.node.last_fault
    assert not state.sent and not state.speeds


def test_speed_motion_status_is_allowed_after_automatic_enable(rig):
    state = running_auto(rig, "speed")
    state.fb.states[2] = 1
    state.tick()
    assert state.node.gate.armed and any(state.speeds[-1])


@pytest.mark.parametrize("mode", ["position", "speed"])
def test_explicit_homing_finishes_before_auto_enable_and_discards_old_targets(rig, mode):
    state = rig("all", control_mode=mode, home_on_start=True, auto_enable=True)
    while state.node.home.pending and state.time < 3.0:
        state.tick()
        assert not state.node.gate.armed
    assert state.node.home.phase == "done" and state.node.auto_enable_pending
    assert not state.speeds
    before = len(state.sent)
    state.tick()
    assert state.node.gate.armed and len(state.sent) == before and not state.speeds
    state.tick()
    assert len(state.sent) > before or state.speeds


def test_homing_fault_does_not_turn_into_automatic_teleoperation(rig):
    state = rig(auto_enable=True)
    state.fb.states[2] = 2
    state.tick()
    assert state.node.home.phase == "aborted" and not state.node.auto_enable_pending
    state.fb.states[2] = 0
    state.tick()
    assert not state.node.gate.armed and not state.sent and not state.speeds


def test_manual_enable_supersedes_startup_auto_enable(rig):
    state = rig(home_on_start=False, auto_enable=True)
    state.tick(glove=False)
    assert not state.enable(True).success
    assert not state.node.auto_enable_pending
    state.tick()
    assert not state.node.gate.armed
    assert state.enable(True).success
    state.tick()
    assert state.node.gate.armed and state.sent


def test_telemetry_reports_pending_then_enabled_startup(rig):
    state = rig(control_mode="speed", home_on_start=False, auto_enable=True)
    state.node.telemetry = Mock()
    state.tick(glove=False)
    data = json.loads(state.node.telemetry.publish.call_args.args[0].data)
    assert data["auto_enable_pending"] and not data["armed"]
    state.tick()
    data = json.loads(state.node.telemetry.publish.call_args.args[0].data)
    assert not data["auto_enable_pending"] and data["armed"]


def test_failed_speed_stop_blocks_reenable_after_auto_session(rig):
    state = running_auto(rig, "speed")
    state.transport.send_speed = Mock(side_effect=RuntimeError("write failed"))
    state.tick()
    assert not state.node.gate.armed and not state.node.auto_enable_pending
    assert state.node.speed_stop_pending
    state.transport.send_speed = state.speeds.append
    before = len(state.speeds)
    state.tick()
    assert not state.node.gate.armed and len(state.speeds) == before
    assert not state.enable(True).success
    assert state.enable(False).success and not state.node.speed_stop_pending
    assert state.speeds[-1] == [0] * 6
    state.tick()
    assert not state.node.gate.armed
    assert state.enable(True).success
