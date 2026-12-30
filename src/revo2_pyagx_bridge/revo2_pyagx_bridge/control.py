"""Fail-closed, feedback-seeded command gate."""

import math
import time

import numpy as np
from revo2_command_model.contract import (
    CHANNELS,
    PERIOD,
    TIMEOUT,
    check_age,
    finite_vector,
)
from revo2_command_model.revo2_joints import joint_names_for_side


def check_tracking(measured, applied):
    if np.max(np.abs(measured - applied)) > 5:
        raise ValueError("measured position trails command by >5 units")


def slew(applied, target, rate, elapsed):
    delta = rate * min(PERIOD, max(0.0, elapsed))
    return applied + np.clip(target - applied, -delta, delta)


def position_rate(rate):
    rate = float(rate)
    if not math.isfinite(rate) or not 0 < rate <= 100:
        raise ValueError("max_units_per_s must be in (0,100]")
    return rate


class Gate:
    """An explicit enable permits *new* targets only; every fault latches off."""

    def __init__(
        self,
        side,
        mapping,
        rate,
        *,
        active_channel="all",
        monotonic=time.monotonic,
        wall=time.time_ns,
    ):
        if side not in ("left", "right") or active_channel not in ("all", *CHANNELS):
            raise ValueError("invalid side or active_channel")
        self.active = np.array([active_channel in ("all", name) for name in CHANNELS])
        self.names = joint_names_for_side(side)
        self.mapping = mapping
        self.rate = position_rate(rate)
        self.clock, self.wall = monotonic, wall
        self.last_stamp = 0
        self.disarm()

    def disarm(self):
        self.armed = False
        self.target = None
        self.last_receipt = None
        self.applied = None

    def fresh(self):
        if self.target is None or self.clock() - self.last_receipt > TIMEOUT:
            raise ValueError("no fresh joint target")
        check_age(self.last_stamp, self.wall())

    def receive(self, names, q, stamp):
        try:
            if self.armed:
                self.fresh()  # A new frame cannot hide a preceding gap.
            if tuple(names) != self.names:
                raise ValueError("unexpected joint names/order/hand side")
            check_age(stamp, self.wall())
            if stamp <= self.last_stamp:
                raise ValueError("non-increasing joint target timestamp")
            self.target = self.mapping.convert(q)
            self.last_stamp, self.last_receipt = stamp, self.clock()
        except ValueError:
            self.disarm()
            raise

    def enable(self, measured):
        self.fresh()
        measured = finite_vector(measured, 6, "measured positions")
        self.mapping.check_feedback_range(measured)
        self.applied = measured.copy()  # never ramp from an assumed open hand
        self.enabled_after_ns = max(self.wall(), self.last_stamp)  # exclude the cached frame even with clock skew
        self.last_sent_stamp, self.last_tick = self.last_stamp, self.clock()
        self.armed = True

    def active_target(self):
        """Latest fresh target received after enable, reusable between glove frames."""
        if not self.armed:
            return None
        try:
            self.fresh()
        except ValueError:
            self.disarm()
            raise
        return self.target if self.last_stamp > self.enabled_after_ns else None

    def step(self):
        """Position mode only: slew the position command once per new target."""
        target = self.active_target()
        if target is None or self.last_sent_stamp == self.last_stamp:
            return None
        now = self.clock()
        self.applied = slew(self.applied, np.where(self.active, target, self.applied),
                            self.rate, now - self.last_tick)
        self.last_sent_stamp, self.last_tick = self.last_stamp, now
        return np.rint(self.applied).astype(int).tolist()
