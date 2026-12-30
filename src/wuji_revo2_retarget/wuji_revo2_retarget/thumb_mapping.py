"""Reference joint_thumb semantics adapted to Wuji's five thumb angles.

Wuji radians: CMC rotation, CMC flexion, CMC abduction, MCP flexion, IP flexion.
Weights/default flexion range are Wuji-specific starting values, not a hardware
calibration. The normalize -> joint range -> scale/offset -> clip sequence is
from Revo-Retargeting's joint_thumb_retargeter.py.
"""

from dataclasses import dataclass
import math

import numpy as np
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS

from .wuji_input import finite_vector, positive


@dataclass(frozen=True)
class ThumbMapping:
    thumb_mode: str = "joint_thumb"
    thumb_meta_axis: int = 0
    thumb_meta_sign: float = 1.0
    thumb_meta_zero_deg: float = 0.0
    thumb_meta_range_deg: float = 45.0
    thumb_prox_cmc_sign: float = 1.0
    thumb_prox_mcp_sign: float = 1.0
    thumb_prox_ip_sign: float = 1.0
    thumb_prox_cmc_zero_deg: float = 0.0
    thumb_prox_mcp_zero_deg: float = 0.0
    thumb_prox_ip_zero_deg: float = 0.0
    thumb_prox_cmc_weight: float = 0.15
    thumb_prox_mcp_weight: float = 0.60
    thumb_prox_ip_weight: float = 0.25
    thumb_prox_zero_deg: float = 0.0
    thumb_prox_range_deg: float = 60.0
    # Reference naming: mcp = robot flexion (thumb_tip), cmp = root (thumb_base).
    thumb_mcp_scale: float = 1.0
    thumb_cmp_scale: float = 1.2
    thumb_joint_offset_deg: float = 6.0
    thumb_mcp_offset_deg: float = 0.0
    thumb_cmp_offset_deg: float = 0.0

    def __post_init__(self):
        # The old label names an upstream algorithm, not the robot model.
        # Canonicalize the alias so changing only its spelling preserves IK state.
        if self.thumb_mode == "revo3_thumb":
            object.__setattr__(self, "thumb_mode", "revo2_legacy")
        if self.thumb_mode not in ("joint_thumb", "revo2_legacy"):
            raise ValueError("thumb_mode must be joint_thumb or revo2_legacy "
                             "(revo3_thumb is a compatibility alias for revo2_legacy)")
        if type(self.thumb_meta_axis) is not int or self.thumb_meta_axis not in (0, 1, 2):
            raise ValueError("thumb_meta_axis must be 0 (CMC rot), 1 (flex), or 2 (abd)")
        for name, value in vars(self).items():
            if name not in ("thumb_mode", "thumb_meta_axis") and not math.isfinite(float(value)):
                raise ValueError(f"{name} must be finite")
        for name in ("thumb_meta_sign", "thumb_prox_cmc_sign", "thumb_prox_mcp_sign", "thumb_prox_ip_sign"):
            if getattr(self, name) not in (-1.0, 1.0):
                raise ValueError(f"{name} must be +1 or -1")
        positive(self.thumb_meta_range_deg, "thumb_meta_range_deg")
        positive(self.thumb_prox_range_deg, "thumb_prox_range_deg")
        weights = self.weights
        if np.any(weights < 0) or weights.sum() <= 0:
            raise ValueError("thumb flexion weights must be nonnegative with a positive sum")
        if self.thumb_mcp_scale < 0 or self.thumb_cmp_scale < 0:
            raise ValueError("thumb output scales must be nonnegative")

    @property
    def weights(self):
        return np.array([self.thumb_prox_cmc_weight, self.thumb_prox_mcp_weight, self.thumb_prox_ip_weight])

    def normalized(self, angles_rad):
        """Return unscaled normalized robot flexion/root; never infer missing angles."""
        if angles_rad is None:
            raise ValueError("joint_thumb requires the five Wuji thumb angles")
        degrees = np.rad2deg(finite_vector(angles_rad, 5, "Wuji thumb angles"))
        meta = self.thumb_meta_sign * (degrees[self.thumb_meta_axis] - self.thumb_meta_zero_deg)
        flex_values = np.maximum(0.0, (degrees[[1, 3, 4]] - [
            self.thumb_prox_cmc_zero_deg, self.thumb_prox_mcp_zero_deg, self.thumb_prox_ip_zero_deg,
        ]) * [self.thumb_prox_cmc_sign, self.thumb_prox_mcp_sign, self.thumb_prox_ip_sign])
        flex = (self.weights / self.weights.sum()) @ flex_values
        return np.clip([
            (flex - self.thumb_prox_zero_deg) / self.thumb_prox_range_deg,
            meta / self.thumb_meta_range_deg,
        ], 0.0, 1.0)

    def targets(self, angles_rad):
        """Unfiltered model radians, in SDK channel order thumb_tip, thumb_base."""
        normalized = self.normalized(angles_rad)
        q = normalized * np.asarray(LIMITS[:2]) * [self.thumb_mcp_scale, self.thumb_cmp_scale]
        q += np.deg2rad([
            self.thumb_joint_offset_deg + self.thumb_mcp_offset_deg,
            self.thumb_joint_offset_deg + self.thumb_cmp_offset_deg,
        ])
        return np.clip(q, 0.0, LIMITS[:2])


THUMB_DEFAULTS = vars(ThumbMapping()).copy()
# GUI ranges for bounded selectors; other numeric fields remain directly editable.
THUMB_RANGES = {"thumb_meta_axis": (0, 2)}
