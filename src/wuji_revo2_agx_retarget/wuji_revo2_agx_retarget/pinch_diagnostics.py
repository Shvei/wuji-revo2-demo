"""Observe the original AGX pair task without changing its targets or caches."""

import numpy as np


FINGERS = ("index", "middle", "ring", "pinky")


class PinchDiagnostics:
    def __init__(self, solver):
        self.solver = solver
        # A separate Pinocchio data cache: diagnostic FK cannot change optimizer
        # residual/Jacobian caches, previous state or the deadzoned output.
        self.kinematics = solver.hand.bind_frames(solver.problem.ids[:5])
        self.tip_names = ("thumb", *FINGERS)
        self.keypoints = [solver.config.landmarks[f"{f}_tip"].keypoint for f in self.tip_names]

    def measure(self, frame, q_output):
        solver = self.solver
        self.kinematics.evaluate(q_output, jacobian=False)
        tips = self.kinematics.positions
        model_pairs = tips[1:] - tips[0]
        source_tips = frame.landmarks[self.keypoints]
        source_pairs = source_tips[1:] - source_tips[0]
        targets = solver.problem.pair_targets
        errors = model_pairs - targets
        pairs = {}
        for i, finger in enumerate(FINGERS):
            pairs[finger] = {
                "source_distance_m": float(np.linalg.norm(source_pairs[i])),
                "target_distance_m": float(np.linalg.norm(targets[i])),
                "model_output_distance_m": float(np.linalg.norm(model_pairs[i])),
                "vector_error_m": float(np.linalg.norm(errors[i])),
                "activation": float(solver.problem.activation[i]),
                "target_vector_m": targets[i].tolist(),
                "model_output_vector_m": model_pairs[i].tolist(),
            }
        near = {}
        tolerance = np.deg2rad(0.25)
        for i, name in enumerate(solver.hand.joint_names):
            if q_output[i] - solver.hand.lower_limits[i] <= tolerance:
                near[name] = "lower"
            elif solver.hand.upper_limits[i] - q_output[i] <= tolerance:
                near[name] = "upper"
        return {
            "task": "scaled_human_tip_relative_vector",
            "model_frame": "urdf_root",
            "model_tip_links": [solver.config.landmarks[f"{f}_tip"].link for f in self.tip_names],
            "input_scale": float(solver.config.scale),
            "activation_center_distance_m": float(solver.problem.pinch.center_distance),
            "activation_slope_per_m": float(solver.problem.pinch.slope),
            "pairs": pairs,
            "near_model_limits": near,
            "model_distance_is_physical_pad_gap": False,
        }
