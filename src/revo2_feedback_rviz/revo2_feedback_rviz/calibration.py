"""SDK measured positions -> model radians; no controller or device access."""

import numpy as np
from revo2_command_model.contract import finite_vector
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS


class FeedbackCalibration:
    def __init__(self, open_sdk, closed_sdk, open_rad, closed_rad):
        self.open_sdk = finite_vector(open_sdk, 6, 'feedback_open_sdk')
        self.closed_sdk = finite_vector(closed_sdk, 6, 'feedback_closed_sdk')
        self.open_rad = finite_vector(open_rad, 6, 'feedback_open_rad')
        self.closed_rad = finite_vector(closed_rad, 6, 'feedback_closed_rad')
        for values in (self.open_sdk, self.closed_sdk):
            if np.any((values < 0) | (values > 100)):
                raise ValueError('SDK display calibration endpoints must be in 0..100')
        for values in (self.open_rad, self.closed_rad):
            if np.any((values < 0) | (values > LIMITS)):
                raise ValueError('Radian display endpoints must be inside Revo2 model limits')
        span = self.closed_sdk - self.open_sdk
        if np.any(np.abs(span) < 1e-9):
            raise ValueError('Each SDK display calibration must have distinct endpoints')
        self.scale = (self.closed_rad - self.open_rad) / span

    def convert(self, measured):
        measured = finite_vector(measured, 6, 'measured Revo2 positions')
        if np.any((measured < 0) | (measured > 100) | (measured != np.rint(measured))):
            raise ValueError('Expected six integer SDK measured positions in 0..100')
        # No clipping to command travel or calibration endpoints: show the
        # feedback, not a fictitious target/command or a clamped measurement.
        return self.open_rad + (measured - self.open_sdk) * self.scale
