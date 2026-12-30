"""Wire-order, timing and calibration contract; no ROS, SDK or CAN on import."""

import numpy as np

from .revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS


def finite_vector(values, count, label):
    vector = np.asarray(values, dtype=float)
    if vector.shape != (count,) or not np.isfinite(vector).all():
        raise ValueError(f"{label} must contain {count} finite numbers")
    return vector.copy()


CHANNELS = (
    "thumb_tip",
    "thumb_base",
    "index_finger",
    "middle_finger",
    "ring_finger",
    "pinky_finger",
)
TIMEOUT = 0.30  # seconds, both source time and local receipt
PERIOD = 0.05  # 20 Hz maximum command rate


def check_age(stamp_ns, now_ns):
    age = (now_ns - stamp_ns) / 1e9
    if stamp_ns <= 0 or not -0.05 <= age <= TIMEOUT:
        raise ValueError(f"stale/future source stamp (age {age:.3f}s); check clock synchronization")


class Mapping:
    def __init__(self, open_rad, closed_rad, open_cmd, closed_cmd):
        self.lo = finite_vector(open_rad, 6, "open_rad")
        self.hi = finite_vector(closed_rad, 6, "closed_rad")
        self.start = finite_vector(open_cmd, 6, "open_cmd")
        self.end = finite_vector(closed_cmd, 6, "closed_cmd")
        if np.any(np.abs(self.hi - self.lo) < 0.001) or any(
            np.any((v < 0) | (v > LIMITS)) for v in (self.lo, self.hi)
        ):
            raise ValueError("invalid radian calibration endpoints")
        if any(np.any((v < 0) | (v > 100) | (v != np.rint(v))) for v in (self.start, self.end)):
            raise ValueError("driver endpoints must be integer 0..100")

    def convert(self, q):
        q = finite_vector(q, 6, "joint positions")
        outside = (q < 0) | (q > LIMITS)
        if np.any(outside):
            details = ", ".join(
                f"{CHANNELS[i]}={float(q[i])!r} (allowed 0..{LIMITS[i]} rad)"
                for i in np.flatnonzero(outside)
            )
            raise ValueError(f"joint positions outside Revo2 model limits (expected radians): {details}")
        u = np.clip((q - self.lo) / (self.hi - self.lo), 0.0, 1.0)
        return self.start + u * (self.end - self.start)

    def check_feedback_range(self, q):
        if np.any(q < np.minimum(self.start, self.end)) or np.any(
            q > np.maximum(self.start, self.end)
        ):
            raise ValueError("measured hand position outside configured travel; refusing to move")
