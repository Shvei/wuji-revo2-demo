"""Wuji joint_thumb mapping and the legacy complete-input revo3_thumb path.

URDF joint origins (metres/radians) from brainco_hand/brainco_{side}.urdf.
The reference tracks the *origins* of the proximal and distal link bodies,
not the URDF's fixed thumb_tip link. No CAD mesh or dynamics engine is needed.
"""

import math

import numpy as np
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS

from .wuji_input import JointTargetFilter
from .thumb_mapping import ThumbMapping


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array(((1, 0, 0), (0, c, -s), (0, s, c)))


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array(((c, 0, s), (0, 1, 0), (-s, 0, c)))


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))


def rpy(r, p, y):
    return rz(y) @ ry(p) @ rx(r)


class Retargeter:
    def __init__(self, side, thumb_mapping=None):
        # Legacy default preserves standalone reference consumers. The ROS node
        # and demo.yaml explicitly select the Wuji joint_thumb profile.
        self.thumb_mapping = thumb_mapping or ThumbMapping(thumb_mode="revo3_thumb")
        # Fixed base joints, then meta and proximal joint origin transforms.
        base = rpy(-1.5707963, 0, 3.14159) @ rpy(1.57, 3.14, 0)
        if side == "right":
            self.origin = base @ [0.005619, 0.019867, 0.027825]
            self.basis = base @ rpy(3.1416, 0, 2.9637)
            self.prox_xyz = np.array([0.0, 0.014227, 0.0])
            self.prox_basis = rpy(-2.9667, -0.23736, 2.9737)
        elif side == "left":
            self.origin = base @ [0.0045, -0.019, 0.027825]
            self.basis = base @ rpy(0, 0, 0.16787)
            self.prox_xyz = np.array([0.0, -0.014227, 0.0])
            self.prox_basis = rpy(0.17488, -0.23736, 2.9737)
        else:
            raise ValueError("side must be left or right")
        self.filter = JointTargetFilter()
        self.reset()

    def reset(self):
        self.meta = 0.0
        self.filtered_tip = None
        self.filter.reset()

    def configure_thumb(self, mapping):
        """Adopt a validated profile without clearing any four-finger EMA history."""
        if not isinstance(mapping, ThumbMapping):
            raise ValueError("Expected a validated ThumbMapping")
        if mapping.thumb_mode != self.thumb_mapping.thumb_mode:
            self.meta = 0.0
            self.filtered_tip = None
        self.thumb_mapping = mapping

    def _spatial_thumb(self, sample):
        tip, ip, mcp = map(np.asarray, (sample.finger_tips[0], sample.thumb_dip, sample.thumb_pip))
        a, b = ip - mcp, tip - ip
        flex = min(
            LIMITS[0], math.acos(np.clip(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)), -1, 1))
        )
        target = tip * 1.13
        self.filtered_tip = (
            target if self.filtered_tip is None else 0.10 * self.filtered_tip + 0.90 * target
        )
        # Work in the metacarpal hinge frame: the only free IK axis is +Z.
        goal = self.basis.T @ (self.filtered_tip - self.origin)
        proximal_goal = self.basis.T @ (mcp * 1.13 - self.origin)
        distal_xyz = self.prox_xyz + self.prox_basis @ rx(flex) @ [0.0, 0.052, 0.0]
        for _ in range(5):  # retarget.yaml: weight 2 for tip and 0.1 for MCP
            rot = rz(self.meta)
            p, t = rot @ self.prox_xyz, rot @ distal_xyz
            err = np.r_[2 * (goal - t), 0.10 * (proximal_goal - p)]
            if np.linalg.norm(err) < 0.0005:
                break
            jac = np.array([-2 * t[1], 2 * t[0], 0, -0.10 * p[1], 0.10 * p[0], 0])
            dq = jac @ err / (jac @ jac + 0.02**2)  # scalar damped least squares
            self.meta = float(np.clip(self.meta + 0.30 * dq, 0.0, LIMITS[1]))
        offset = math.radians(6.0)
        return [0.75 * flex + offset, 1.2 * self.meta + offset]

    def solve(self, sample):
        thumb = (self.thumb_mapping.targets(sample.thumb_angles_rad)
                 if self.thumb_mapping.thumb_mode == "joint_thumb"
                 else self._spatial_thumb(sample))
        four = [
            sum(
                w * max(0.0, math.radians(sample.ergonomics[f"{f}{j}Stretch"]))
                for w, j in zip((0.50, 0.35, 0.15), ("MCP", "PIP", "DIP"))
            )
            for f in ("Index", "Middle", "Ring", "Pinky")
        ]
        return self.filter.update(
            np.clip([*thumb, *four], 0, LIMITS)
        )
