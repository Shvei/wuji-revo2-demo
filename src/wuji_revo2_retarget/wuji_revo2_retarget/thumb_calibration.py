"""Offline four-pose affine calibration; no ROS nodes or hardware operations.

The bounded grid, loss and runtime scale/offset conversion are taken from the
reference revo3_thumb_retargeter. Raw observations here use Wuji joint semantics,
not the reference spatial IK. Pose labels/intervals and desired anchors must be
chosen by the operator; there is no automatic contact/pose inference.
"""

import numpy as np
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS

POSE_ORDER = ("open", "rotate", "pinch", "flex")
REFERENCE_ANCHORS = {
    "open": (0.12, 0.25), "rotate": (0.18, 0.88),
    "pinch": (0.72, 0.72), "flex": (0.90, 0.35),
}


def fit_affine(raw, targets):
    """Reference fit: clip(a*x+b), MSE + .1*((a-1)**2+b**2)."""
    x, y = np.asarray(raw, dtype=float), np.asarray(targets, dtype=float)
    if x.shape != y.shape or x.ndim != 1 or not x.size or not np.isfinite([x, y]).all():
        raise ValueError("Calibration requires matching nonempty finite vectors")
    if np.any((x < 0) | (x > 1) | (y < 0) | (y > 1)):
        raise ValueError("Normalized observations and anchors must be in [0, 1]")
    # Vectorize b only. np.argmin's first tie preserves the reference loop order.
    b_values = np.linspace(-0.35, 0.35, 141)
    best = None
    for a in np.linspace(0.5, 1.6, 111):
        pred = np.clip(a * x + b_values[:, None], 0, 1)
        mse = np.mean((pred - y) ** 2, axis=1)
        loss = mse + 0.1 * ((a - 1.0) ** 2 + b_values ** 2)
        index = int(np.argmin(loss))
        if best is None or float(loss[index]) < best["loss"]:
            best = dict(a=float(a), b=float(b_values[index]), loss=float(loss[index]),
                        rmse=float(np.sqrt(mse[index])))
    return best


def calibrate_poses(times, angles_rad, intervals, mapping, anchors):
    """Fit both outputs using per-pose median raw normalized observations.

    Intervals are seconds relative to bag start (not relative to first angle).
    The supplied anchors are desired *robot* normalized flexion/root, not glove
    joint angles or feedback endpoints. Returns changes only, never applies them.
    """
    t, angles = np.asarray(times, dtype=float), np.asarray(angles_rad, dtype=float)
    if t.ndim != 1 or angles.shape != (len(t), 5) or not len(t) or not np.isfinite(t).all():
        raise ValueError("Expected finite sample times and an N x 5 thumb angle array")
    if not np.isfinite(angles).all() or np.any(np.diff(t) < 0):
        raise ValueError("Thumb samples must be finite and ordered by bag time")
    if mapping.thumb_mode != "joint_thumb":
        raise ValueError("Four-pose joint calibration requires thumb_mode=joint_thumb")
    observations, targets, records = [], [], {}
    last_end = -np.inf
    for name in POSE_ORDER:
        interval = np.asarray(intervals.get(name), dtype=float)
        anchor = np.asarray(anchors.get(name), dtype=float)
        if (interval.shape != (2,) or not np.isfinite(interval).all()
                or interval[0] < 0 or interval[0] >= interval[1] or interval[0] < last_end):
            raise ValueError(f"{name}: choose ordered, nonoverlapping start/end seconds")
        if anchor.shape != (2,) or not np.isfinite(anchor).all() or np.any((anchor < 0) | (anchor > 1)):
            raise ValueError(f"{name}: anchor must contain flexion/root in [0, 1]")
        selected = angles[(t >= interval[0]) & (t < interval[1])]
        if not len(selected):
            raise ValueError(f"{name}: no angle samples in the selected interval")
        raw = np.array([mapping.normalized(a) for a in selected])
        median = np.median(raw, axis=0)
        observations.append(median)
        targets.append(anchor)
        records[name] = dict(interval_s=interval.tolist(), sample_count=len(selected),
                             input_thumb_median_deg=np.rad2deg(np.median(selected, axis=0)).tolist(),
                             normalized_median=median.tolist(), normalized_std=raw.std(axis=0).tolist(),
                             anchor=anchor.tolist())
        last_end = interval[1]
    observations, targets = np.array(observations), np.array(targets)
    fits = [fit_affine(observations[:, i], targets[:, i]) for i in range(2)]
    # Robot lower limits are zero. Runtime offset compensates the shared offset.
    # Clipping the resulting angle equals clipping a*n+b to the normalized range.
    changes = {"thumb_mode": "joint_thumb"}
    for i, prefix in enumerate(("thumb_mcp", "thumb_cmp")):
        changes[prefix + "_scale"] = fits[i]["a"]
        changes[prefix + "_offset_deg"] = float(
            fits[i]["b"] * np.rad2deg(LIMITS[i]) - mapping.thumb_joint_offset_deg)
    report = dict(poses=records, flexion_fit=fits[0], root_fit=fits[1], changes=changes,
                  note="Offline mapping fit only; anchors are not measured physical contact or hardware endpoints.")
    return changes, report
