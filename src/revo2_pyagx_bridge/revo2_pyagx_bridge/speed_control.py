"""Revo-Retargeting split Python controller equations, isolated from ROS and hardware.

AngularSpeedPD input: six joint angles (rad); output: signed rad/s. Only
SdkSpeedAdapter knows pyAgxArm position calibration and integer speed units.
See SOURCE_NOTES.md and the independent reference traces for provenance.
"""
from dataclasses import dataclass, fields
import math

import numpy as np

CONTROL_PERIOD = 0.01  # upstream's 100 Hz software loop, not the CAN write rate


@dataclass(frozen=True)
class SpeedProfile:
    target_filter_alpha: float = 0.45
    target_filter_fast_alpha: float = 0.9
    target_filter_fast_threshold: float = 0.095993109
    velocity_kp: float = 2.4
    velocity_kd: float = 0.0
    derivative_alpha: float = 0.25
    velocity_deadband: float = 0.013962634
    velocity_max: float = 2.094395102
    velocity_slew_rate: float = 1.0  # upstream: rad/s change per controller update
    thumb_velocity_deadband: float = 0.020943951
    thumb_velocity_min: float = 0.0
    thumb_velocity_kp_scale: float = 2.4
    thumb_velocity_brake_zone: float = 0.209439510
    thumb_velocity_brake_max: float = 0.628318531
    ring_velocity_deadband: float = 0.020943951
    ring_velocity_min: float = 0.0
    ring_velocity_kp_scale: float = 1.5
    four_finger_extension_velocity_scale: float = 1.5

    def __post_init__(self):
        for f in fields(self):
            value = getattr(self, f.name)
            if not math.isfinite(value):
                raise ValueError(f'invalid speed controller parameter: {f.name}')
            if f.name.endswith('alpha'):
                object.__setattr__(self, f.name, min(1.0, max(0.0, value)))
            elif f.name not in ('velocity_kp', 'velocity_kd'):
                object.__setattr__(self, f.name, max(0.0, value))
        object.__setattr__(self, 'target_filter_fast_alpha',
                           max(self.target_filter_alpha, self.target_filter_fast_alpha))


class AngularSpeedPD:
    def __init__(self, profile):
        self.reset()
        self.configure(profile)

    def configure(self, profile):
        """Update gains/limits without resetting filter, derivative or slew history."""
        self.p = profile
        self.gains = np.array([profile.thumb_velocity_kp_scale]*2 + [1., 1., profile.ring_velocity_kp_scale, 1.])
        self.deadbands = np.array([profile.thumb_velocity_deadband]*2 + [profile.velocity_deadband]*2
                                  + [profile.ring_velocity_deadband, profile.velocity_deadband])
        self.minima = np.minimum(profile.velocity_max, [profile.thumb_velocity_min]*2
                                 + [0., 0., profile.ring_velocity_min, 0.])
        self.epsilon = min(0.002, max(1e-6, profile.velocity_max * 1e-3))
        np.clip(self.command, -profile.velocity_max, profile.velocity_max, out=self.command)

    def reset(self):
        self.last_time = self.target = None
        self.error = np.zeros(6)
        self.derivative = np.zeros(6)
        self.command = np.zeros(6)

    def step(self, target, actual, now):
        p = self.p
        # The bridge checks target and feedback freshness. The PD uses elapsed time, not a second watchdog.
        dt = 0.1 if self.last_time is None else max(now - self.last_time, 0.001)
        if self.target is None:
            self.target = target.copy()
        else:
            delta = target - self.target
            fast = (p.target_filter_fast_threshold > 0) & (np.abs(delta) >= p.target_filter_fast_threshold)
            alpha = np.where(fast, p.target_filter_fast_alpha, p.target_filter_alpha)
            self.target = (1.0 - alpha) * self.target + alpha * target
        error = self.target - actual
        raw_derivative = (error - self.error) / dt
        self.derivative = (1.0 - p.derivative_alpha) * self.derivative + p.derivative_alpha * raw_derivative
        self.last_time, self.error = now, error
        velocity = (p.velocity_kp * error + p.velocity_kd * self.derivative) * self.gains
        if not np.all(np.isfinite(velocity)):
            raise ValueError('non-finite PD speed command')
        outside = np.abs(error) > self.deadbands
        velocity[~outside] = 0.0
        # Extension is negative in joint coordinates, independent of SDK calibration direction.
        velocity[2:] *= np.where(velocity[2:] < 0, p.four_finger_extension_velocity_scale, 1.0)
        velocity = np.clip(velocity, -p.velocity_max, p.velocity_max)
        use_min = outside & (np.abs(velocity) < self.minima)
        velocity[use_min] = np.sign(error[use_min]) * self.minima[use_min]
        if p.thumb_velocity_brake_zone > 0 and p.thumb_velocity_brake_max > 0:
            distance = np.abs(error[:2])
            brake = min(p.velocity_max, p.thumb_velocity_brake_max) * distance / p.thumb_velocity_brake_zone
            cap = np.where(distance < p.thumb_velocity_brake_zone, brake, p.velocity_max)
            velocity[:2] = np.clip(velocity[:2], -cap, cap)
        # Stop immediately in deadband; on reversal start this step from zero, as upstream does.
        self.command[(np.abs(velocity) < self.epsilon) | (velocity * self.command < 0)] = 0.0
        self.command += np.clip(velocity - self.command, -p.velocity_slew_rate, p.velocity_slew_rate)
        self.command[np.abs(self.command) < self.epsilon] = 0.0
        return self.command.copy()


class SdkSpeedAdapter:
    def __init__(self, mapping, speed_scale, max_speed):
        if not math.isfinite(speed_scale) or speed_scale <= 0:
            raise ValueError('sdk_speed_per_rad_s must be finite and positive')
        if type(max_speed) is not int or not 1 <= max_speed <= 100:
            raise ValueError('max_abs_speed_sdk must be an integer in 1..100')
        self.mapping, self.speed_scale, self.max_speed = mapping, speed_scale, max_speed
        span = mapping.end - mapping.start
        # A locked position channel has no inverse: use a constant angle and always send speed zero.
        self.rad_per_unit = np.divide(mapping.hi - mapping.lo, span, out=np.zeros(6), where=span != 0)
        self.lower, self.upper = np.minimum(mapping.start, mapping.end), np.maximum(mapping.start, mapping.end)

    def angles(self, position):
        return self.mapping.lo + (position - self.mapping.start) * self.rad_per_unit

    def speeds(self, angular_velocity, measured, active):
        speed = angular_velocity * np.sign(self.rad_per_unit) * self.speed_scale
        if not np.all(np.isfinite(speed)):
            raise ValueError('non-finite SDK speed conversion')
        outward = ((measured <= self.lower) & (speed < 0)) | ((measured >= self.upper) & (speed > 0))
        bounded = np.where(active & ~outward, np.clip(speed, -self.max_speed, self.max_speed), 0.0)
        return np.rint(bounded).astype(int).tolist()
