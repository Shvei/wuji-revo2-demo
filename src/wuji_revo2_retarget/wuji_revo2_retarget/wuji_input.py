"""ROS-independent Wuji Glove input validation and Revo2 coordinate adaptation.

This adapter consumes named SDK skeleton points in metres and joint angles in
radians. It does not manufacture MANUS messages or infer angle values from EMF
sensor poses. Spatial alignment is a configurable initial wrist-frame mapping,
not an individual glove/robot calibration.
"""

from collections import OrderedDict
from dataclasses import dataclass
from typing import Mapping

import numpy as np

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
FOUR_FINGERS = FINGERS[1:]
ROLES = {finger: ("cmc", "mcp", "ip", "tip") if finger == "thumb"
         else ("mcp", "pip", "dip", "tip") for finger in FINGERS}
KEYPOINTS = ("wrist",) + tuple(
    f"{finger}_{role}" for finger in FINGERS for role in ROLES[finger]
)
SDK_NAMES = ("wrist",) + tuple(
    f"{finger}_{role}" if finger in ("thumb", "pinky")
    else f"{finger}_finger_{role}"
    for finger in FINGERS for role in ROLES[finger]
)
# SDK wrist: X toward the thumb, Z toward the elbow. In the current BrainCo
# MuJoCo import, radial is +/-Y and distal is +Z. Both mappings are rotations.
DEFAULT_ROTATIONS = {
    "right": ((0., 1., 0.), (1., 0., 0.), (0., 0., -1.)),
    "left": ((0., -1., 0.), (-1., 0., 0.), (0., 0., -1.)),
}
FOUR_ANGLE_INDICES = (0, 2, 3)  # MCP flexion, PIP, DIP; omit MCP abduction.


def positive(value, label):
    """Validate a finite positive configuration value."""
    value = float(value)
    if not np.isfinite(value) or value <= 0:
        raise ValueError(f"{label} must be finite and positive")
    return value


def finite_vector(value, count, label):
    """Copy a fixed-length finite configuration vector."""
    vector = np.asarray(value, dtype=float)
    if vector.shape != (count,) or not np.isfinite(vector).all():
        raise ValueError(f"{label} must contain {count} finite values")
    return vector.copy()


def valid_stamp(stamp_ns):
    """Reject absent/nonpositive source timestamps instead of restamping them."""
    if isinstance(stamp_ns, bool) or not isinstance(stamp_ns, (int, np.integer)):
        raise ValueError("Source timestamp must be an integer number of nanoseconds")
    if stamp_ns <= 0:
        raise ValueError("Source timestamp must be positive")
    return int(stamp_ns)


@dataclass(frozen=True)
class SkeletonSample:
    stamp_ns: int
    points: Mapping[str, np.ndarray]


@dataclass(frozen=True)
class AngleSample:
    stamp_ns: int
    ergonomics: Mapping[str, float]
    thumb_angles_rad: tuple | None = None


@dataclass(frozen=True)
class RetargetSample:
    stamp_ns: int
    finger_tips: list
    thumb_pip: list
    thumb_dip: list
    ergonomics: dict
    thumb_angles_rad: tuple | None = None


class WujiInputAdapter:
    """Validate complete, explicitly named Wuji frames for one hand."""

    def __init__(self, side="right", *, rotation=None, position_scale=1.,
                 position_offset=(0., 0., 0.), min_confidence=0., max_reach=0.5,
                 four_angle_signs=None, four_angle_zero_offsets_rad=None):
        if side not in DEFAULT_ROTATIONS:
            raise ValueError("Wuji adapter side must be left or right")
        self.side = side
        self.skeleton_frame = f"{side[0]}_wrist"
        self.angles_frame = f"{side[0]}_hand_emf_tx"
        values = DEFAULT_ROTATIONS[side] if rotation is None else rotation
        self.rotation = np.asarray(values, dtype=float).reshape(3, 3)
        if (not np.isfinite(self.rotation).all()
                or not np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(self.rotation), 1., atol=1e-6)):
            raise ValueError("rotation must be a finite proper orthonormal 3x3 matrix")
        self.position_scale = positive(position_scale, "position_scale")
        self.position_offset = finite_vector(position_offset, 3, "position_offset")
        self.max_reach = positive(max_reach, "max_reach")
        self.min_confidence = float(min_confidence)
        if not np.isfinite(self.min_confidence):
            raise ValueError("min_confidence must be finite; SDK range is not assumed")
        signs = np.ones(12) if four_angle_signs is None else four_angle_signs
        zeros = np.zeros(12) if four_angle_zero_offsets_rad is None else four_angle_zero_offsets_rad
        self.angle_signs = finite_vector(signs, 12, "four_angle_signs").reshape(4, 3)
        if not np.all(np.isclose(np.abs(self.angle_signs), 1.)):
            raise ValueError("four_angle_signs entries must be +1 or -1")
        self.angle_zeros = finite_vector(zeros, 12, "four_angle_zero_offsets_rad").reshape(4, 3)
        self.aliases = dict(zip(SDK_NAMES, KEYPOINTS))
        self.aliases.update({name: name for name in KEYPOINTS})

    def _confidence(self, values, count):
        scores = finite_vector(values, count, "confidence")
        if np.any(scores < self.min_confidence):
            raise ValueError("Frame confidence is below the configured threshold")

    def skeleton(self, stamp_ns, frame_id, names, positions, confidences):
        """Validate 21 points and align their positions to retarget coordinates."""
        stamp_ns = valid_stamp(stamp_ns)
        if frame_id != self.skeleton_frame:
            raise ValueError(f"Expected skeleton frame {self.skeleton_frame}, got {frame_id!r}")
        if len(names) != len(KEYPOINTS):
            raise ValueError("Skeleton must contain exactly 21 named points")
        points = np.asarray(positions, dtype=float)
        if points.shape != (21, 3) or not np.isfinite(points).all():
            raise ValueError("Skeleton positions must be finite (21,3) metre values")
        self._confidence(confidences, 21)
        ordered = {}
        for name, point in zip(names, points):
            canonical = self.aliases.get(name)
            if canonical is None or canonical in ordered:
                raise ValueError(f"Unknown or duplicate skeleton point: {name!r}")
            ordered[canonical] = point
        if set(ordered) != set(KEYPOINTS):
            raise ValueError("Skeleton is missing anatomical points")
        wrist = ordered["wrist"]
        if max(np.linalg.norm(point - wrist) for point in ordered.values()) > self.max_reach:
            raise ValueError("Skeleton exceeds max_reach; check metre units")
        for finger in FINGERS:
            chain = np.array([ordered[f"{finger}_{role}"] for role in ROLES[finger]])
            if np.any(np.linalg.norm(np.diff(chain, axis=0), axis=1) < 1e-6):
                raise ValueError(f"Degenerate {finger} bone; do not zero-pad missing points")
        longitudinal = ordered["middle_mcp"] - wrist
        lateral = ordered["index_mcp"] - ordered["pinky_mcp"]
        if np.linalg.norm(np.cross(longitudinal, lateral)) < 1e-8:
            raise ValueError("Degenerate wrist/MCP palm geometry")
        aligned = {
            name: self.rotation @ (point - wrist) * self.position_scale + self.position_offset
            for name, point in ordered.items()
        }
        return SkeletonSample(stamp_ns, aligned)

    def angles(self, stamp_ns, frame_id, names, angles, confidences):
        """Keep raw thumb radians; map four-finger radians to degree ergonomics."""
        stamp_ns = valid_stamp(stamp_ns)
        if frame_id != self.angles_frame:
            raise ValueError(f"Expected angle source frame {self.angles_frame}, got {frame_id!r}")
        if len(names) != 5 or len(angles) != 5 or set(names) != set(FINGERS):
            raise ValueError("Joint angles require exactly five uniquely named fingers")
        self._confidence(confidences, 5)
        by_finger = {}
        for name, values in zip(names, angles):
            array = np.asarray(values, dtype=float)
            expected = 5 if name == "thumb" else 4
            if array.ndim != 1 or not np.isfinite(array).all():
                raise ValueError(f"Invalid finite angle array for {name}")
            # Current ROS driver truncates four fingers to 4 valid entries. Also
            # accept the SDK's 5-slot representation only with a zero padding slot.
            padded = expected == 4 and len(array) == 5 and abs(array[4]) < 1e-9
            if len(array) != expected and not padded:
                raise ValueError(f"{name} must have {expected} valid angles (rad)")
            by_finger[name] = array[:expected]
        ergonomics = {}
        for index, finger in enumerate(FOUR_FINGERS):
            values = (by_finger[finger][list(FOUR_ANGLE_INDICES)] - self.angle_zeros[index])
            values = np.rad2deg(values * self.angle_signs[index])
            for suffix, value in zip(("MCP", "PIP", "DIP"), values):
                ergonomics[f"{finger.title()}{suffix}Stretch"] = float(value)
        return AngleSample(stamp_ns, ergonomics, tuple(by_finger["thumb"]))

    @staticmethod
    def combine(skeleton, angles):
        """Require an exact source-time match; never combine unrelated frames."""
        if skeleton.stamp_ns != angles.stamp_ns:
            raise ValueError("Skeleton and joint angles must share the source timestamp")
        points = skeleton.points
        return RetargetSample(
            skeleton.stamp_ns,
            [points[f"{finger}_tip"].tolist() for finger in FINGERS],
            points["thumb_mcp"].tolist(),  # MANUS PIP argument: proximal thumb endpoint.
            points["thumb_ip"].tolist(),   # MANUS DIP argument: thumb IP endpoint.
            dict(angles.ergonomics),
            angles.thumb_angles_rad,
        )


class ExactFrameSynchronizer:
    """Bounded exact-time pair cache, with one output per increasing timestamp."""

    def __init__(self, capacity=8):
        if not isinstance(capacity, int) or capacity <= 0:
            raise ValueError("Pair cache capacity must be a positive integer")
        self.capacity = capacity
        self.pending = OrderedDict()
        self.rejected = OrderedDict()
        self.last_stamp_ns = 0

    def clear(self):
        """Discard incomplete pairs, preserving the no-replay watermark."""
        self.pending.clear()

    def reject(self, stamp_ns):
        """Quarantine a malformed source frame, including its later counterpart."""
        self.pending.pop(stamp_ns, None)
        self.rejected[stamp_ns] = None
        while len(self.rejected) > self.capacity:
            self.rejected.popitem(last=False)

    def push(self, kind, sample, received_at):
        """Return (skeleton, angles, oldest_receipt) when a fresh pair is ready."""
        if kind not in ("skeleton", "angles"):
            raise ValueError("Unknown Wuji stream kind")
        received_at = float(received_at)
        if not np.isfinite(received_at):
            raise ValueError("Receipt time must be finite")
        if sample.stamp_ns <= self.last_stamp_ns or sample.stamp_ns in self.rejected:
            return None
        frame = self.pending.setdefault(sample.stamp_ns, {})
        if kind in frame:  # Duplicates do not refresh receipt-time watchdogs.
            return None
        frame[kind] = (sample, received_at)
        while len(self.pending) > self.capacity:
            self.pending.popitem(last=False)
        if "skeleton" not in frame or "angles" not in frame:
            return None
        self.last_stamp_ns = sample.stamp_ns
        self.pending = OrderedDict(
            (stamp, value) for stamp, value in self.pending.items()
            if stamp > self.last_stamp_ns
        )
        return (frame["skeleton"][0], frame["angles"][0],
                min(frame["skeleton"][1], frame["angles"][1]))


class JointTargetFilter:
    """The existing retarget output EMA, without a cached-message publisher."""

    def __init__(self, alpha=0.45, fast_alpha=0.9, fast_threshold=0.095993109):
        self.alpha = float(alpha)
        self.fast_alpha = float(fast_alpha)
        self.threshold = float(fast_threshold)
        if (not all(np.isfinite(x) for x in (self.alpha, self.fast_alpha, self.threshold))
                or not 0 < self.alpha <= 1 or not 0 < self.fast_alpha <= 1
                or self.threshold < 0):
            raise ValueError("Filter alphas must be in (0,1], threshold nonnegative")
        self.previous = None

    def reset(self):
        self.previous = None

    def update(self, target):
        target = finite_vector(target, 6, "Revo2 target")
        if self.previous is None:
            self.previous = target.copy()
        else:
            alpha = np.where(np.abs(target - self.previous) >= self.threshold,
                             self.fast_alpha, self.alpha) if self.threshold > 0 else self.alpha
            previous = self.previous
            blended = (1 - alpha) * previous + alpha * target
            # An EMA with weights in [0, 1] cannot leave the interval between its
            # inputs. Roundoff at a held joint limit can otherwise add one ULP.
            self.previous = np.clip(blended, np.minimum(previous, target), np.maximum(previous, target))
        return self.previous.copy()
