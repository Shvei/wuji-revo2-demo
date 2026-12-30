"""One startup move to SDK position 0. Never arms the teleoperation gate."""

import numpy as np
from revo2_command_model.contract import PERIOD, TIMEOUT

from .control import check_tracking, slew


class StartupHome:
    def __init__(self, gate):
        self.gate = gate
        self.rate = min(gate.rate, 15.0)
        self.phase = 'waiting'
        self.reason = ''
        self.deadline = gate.clock() + 10.0
        self.zero_since = None
        self.command_started = False

    @property
    def pending(self):
        return self.phase in ('waiting', 'moving')

    def abort(self, reason):
        self.phase, self.reason = 'aborted', reason

    def check_time(self):
        now = self.gate.clock()
        if now >= self.deadline:
            raise ValueError(f'startup homing timed out ({self.phase})')
        if self.phase == 'moving' and now - self.last_tick > TIMEOUT:
            raise ValueError('startup homing control loop timed out')

    def step(self, measured):
        """Called only with validated feedback. Return a changed six-position command or None."""
        if not self.pending:
            return None
        self.check_time()
        gate = self.gate
        gate.mapping.check_feedback_range(measured)
        if self.phase == 'waiting' and gate.target is None:
            return None  # no motion if the glove/retarget never started
        gate.fresh()  # glove pose is a heartbeat only; it is never the homing target
        now = gate.clock()
        if self.phase == 'waiting':
            self.rate = min(gate.rate, 15.0)  # freeze the rate and corresponding deadline for this move
            self.applied = measured.copy()
            self.goal = np.where(gate.active, 0.0, measured)  # explicitly hold inactive channels
            if np.any(np.minimum(gate.mapping.start, gate.mapping.end)[gate.active] > 0):
                raise ValueError('SDK zero is outside configured travel for a selected channel')
            self.last_cmd = measured.astype(int).tolist()
            self.last_tick = now
            distance = np.max(np.abs(measured - self.goal))
            self.deadline = now + min(30.0, 1.5 * distance / self.rate + 3.0)
            self.phase = 'moving'

        check_tracking(measured, self.applied)
        self.applied = slew(self.applied, self.goal, self.rate, now - self.last_tick)
        self.last_tick = now
        cmd = np.rint(self.applied).astype(int).tolist()
        if np.all(self.applied[gate.active] == 0) and np.all(measured[gate.active] == 0):
            # Longer than the SDK cache freshness window: one cached zero cannot confirm arrival.
            if self.zero_since is None:
                self.zero_since = now
            elif now - self.zero_since >= TIMEOUT + PERIOD:
                self.phase = 'done'
        else:
            self.zero_since = None
        if cmd == self.last_cmd:
            return None
        self.command_started = True
        self.last_cmd = cmd
        return cmd
