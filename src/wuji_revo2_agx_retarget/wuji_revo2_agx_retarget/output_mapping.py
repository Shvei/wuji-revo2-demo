"""Name-based model-angle adaptation to the unchanged ROS Revo2 contract."""

import numpy as np

from revo2_command_model.contract import finite_vector
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD, joint_names_for_side


class Revo2JointMapper:
    def __init__(self, hand, side):
        self.names = tuple(joint_names_for_side(side))
        model_names = tuple(hand.joint_names)
        if hand.nq != 6 or len(model_names) != 6 or set(model_names) != set(self.names):
            raise ValueError("AGX model must have exactly the six named independent Revo2 joints")
        self.indices = np.array([model_names.index(name) for name in self.names])
        self.lower = finite_vector(hand.lower_limits, 6, "AGX lower limits")[self.indices]
        self.upper = finite_vector(hand.upper_limits, 6, "AGX upper limits")[self.indices]
        self.span = self.upper - self.lower
        if np.any(self.span <= 0):
            raise ValueError("AGX Revo2 joint ranges must be positive")
        self.contract_upper = np.asarray(REVO2_JOINT_UPPER_LIMITS_RAD)

    def convert(self, q):
        ordered = finite_vector(q, 6, "AGX joint output")[self.indices]
        if np.any(ordered < self.lower - 1e-9) or np.any(ordered > self.upper + 1e-9):
            raise ValueError("AGX output outside its robot model joint limits")
        # Preserve normalized motor travel, not raw angles from a different URDF.
        # The existing bridge then applies its own open/closed command calibration.
        normalized = np.clip((ordered - self.lower) / self.span, 0.0, 1.0)
        return np.clip(normalized * self.contract_upper, 0.0, self.contract_upper)
