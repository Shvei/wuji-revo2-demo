"""Startup homing and position-mode integration tests."""

from unittest.mock import Mock

import pytest


@pytest.mark.parametrize('channel', ['index_finger', 'all'])
def test_home_then_manual_enable_only(rig, channel):
    s = rig(channel, max_units_per_s=100.)  # homing is still capped at 15/s
    initial = s.fb.positions.copy()
    s.available = False
    s.tick()
    assert not s.sent and s.node.home.phase == 'waiting'  # acquisition, no probe command
    s.available = True
    s.tick()
    assert not s.sent and not s.enable(True).success
    while s.node.home.pending and s.time < 3:
        s.tick()
    assert s.node.home.phase == 'done' and not s.node.gate.armed
    goal = [0]*6 if channel == 'all' else [7, 8, 0, 9, 10, 11]
    assert s.sent and s.fb.positions == goal
    for old, new in zip([initial]+s.sent, s.sent):
        assert all(0 <= a-b <= 1 for a, b in zip(old, new))  # no jump-to-zero
        if channel != 'all':
            assert new[:2] + new[3:] == initial[:2] + initial[3:]
    before = s.sent.copy()
    assert not s.enable(True).success  # no pre-home input may arm the gate
    s.tick()
    assert s.sent == before and s.enable(True).success
    s.node.tick()
    assert s.sent == before  # needs a new post-enable glove frame
    s.tick()
    assert s.sent[-1][2] > 0


def test_already_zero_requires_feedback_confirmation_and_never_writes(rig):
    s = rig()
    s.fb.positions[2] = 0
    for _ in range(6):
        s.tick()
    assert s.node.home.pending and not s.sent
    for _ in range(6):
        s.tick()
    assert s.node.home.phase == 'done' and not s.sent


def test_movement_seen_before_first_command_cancels_startup_home(rig):
    s = rig()
    s.tick()  # seeded from idle measurements, no command yet
    s.fb.states[2] = 1
    s.tick()
    assert not s.sent and s.node.home.phase == 'aborted'


@pytest.mark.parametrize('problem', ['stall', 'invalid current feedback', 'wrong side', 'running', 'range',
                                     'zero outside travel', 'missing CAN', 'missing glove'])
def test_home_preflight_failure_is_latched_without_writes(rig, problem):
    s = rig(**({'open_cmd': [0., 0., 3., 0., 0., 0.]} if problem == 'zero outside travel' else {}))
    if problem == 'stall': s.fb.states[3] = 2  # held motor still guarded
    if problem == 'invalid current feedback': s.fb.currents[1] = float('nan')
    if problem == 'wrong side': s.fb.side = 'left'
    if problem == 'running': s.fb.states[4] = 1
    if problem == 'range': s.fb.positions[2] = 40
    if problem == 'missing CAN': s.available = False
    s.tick(glove=problem != 'missing glove')
    if problem.startswith('missing'):
        assert s.node.home.phase == 'waiting'
        s.tick(10.1, glove=False)
    assert s.node.home.phase == 'aborted' and not s.enable(True).success
    assert not s.sent


@pytest.mark.parametrize('fault', ['stall', 'feedback loss', 'timer gap', 'glove gap', 'input fault',
                                   'cancel', 'tracking error', 'never reaches zero'])
def test_fault_mid_home_stops_writes_and_does_not_auto_restart(rig, fault):
    s = rig()
    s.tick(); s.tick()
    assert s.sent and s.node.home.phase == 'moving'
    if fault == 'stall': s.fb.states[2] = 2
    if fault == 'feedback loss': s.available = False
    if fault == 'timer gap': s.tick(.4, glove=False)
    if fault == 'glove gap':
        for _ in range(8): s.tick(glove=False)
    if fault == 'input fault': s.node.trip('Wuji input fault')
    if fault == 'cancel': assert s.enable(False).success
    if fault == 'tracking error': s.fb.positions[2] = 18
    if fault == 'never reaches zero':
        s.fb.positions[2] = 4
        s.track = False
        for _ in range(100): s.tick()
        assert 'timed out' in s.node.home.reason
    s.tick()
    assert s.node.home.phase == 'aborted'
    before = s.sent.copy()
    s.available, s.fb.states, s.fb.positions[2] = True, [0]*6, 4
    for _ in range(6): s.tick()
    assert not s.enable(True).success and s.sent == before and not s.node.gate.armed


def test_default_read_only_unchanged_even_when_glove_is_present(rig):
    s = rig(home_on_start=False)
    for _ in range(20): s.tick()
    assert s.node.home is None and not s.sent


@pytest.mark.parametrize('code,current', [(2, -9), (2, -121), (255, 127)])
def test_trip_snapshot_uses_faulting_poll_and_last_actual_send(rig, monkeypatch, code, current):
    s = rig(home_on_start=False)
    log = Mock()
    monkeypatch.setattr(s.node, 'get_logger', lambda: log)
    s.tick()
    assert s.enable(True).success
    s.tick()
    before = s.sent.copy()
    s.fb.positions[2], s.fb.states[2], s.fb.currents[2] = 5, code, current
    s.tick()
    assert not s.node.gate.armed and s.sent == before
    s.fb.positions[2], s.fb.states[2], s.fb.currents[2] = 3, 0, 1
    s.tick()
    snapshots = [c.args[0] for c in log.error.call_args_list if 'Trip snapshot' in c.args[0]]
    assert len(snapshots) == 1
    assert (f'index_finger: target=30.0 last_sent={before[-1][2]} '
            f'position=5 current_sdk={current} state={code}') in snapshots[0]
    # A fault before the first send of a new enable must not report the previous session's command.
    assert s.enable(True).success
    s.fb.states[2] = 2
    s.tick()
    assert 'last_sent=n/a' in log.error.call_args.args[0] and s.sent == before
