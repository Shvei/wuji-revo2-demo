"""Validate Wuji skeletons without using joint angles or the legacy wrist rotation."""

import numpy as np

from wuji_revo2_retarget.wuji_input import KEYPOINTS, WujiInputAdapter


class WujiSkeletonAdapter:
    def __init__(self, side, *, min_confidence=0.1, max_reach_m=0.5):
        self.validator = WujiInputAdapter(
            side, rotation=np.eye(3), min_confidence=min_confidence, max_reach=max_reach_m,
        )

    def skeleton(self, stamp_ns, frame_id, names, positions, confidences):
        sample = self.validator.skeleton(stamp_ns, frame_id, names, positions, confidences)
        # AGX estimates its palm plane from these four points. Reject an ambiguous
        # plane before its SVD normalization can introduce NaNs or arbitrary axes.
        points = self.landmarks(sample)
        palm = points[[0, 5, 13, 17]]
        _, values, vectors = np.linalg.svd(palm - palm.mean(axis=0), full_matrices=False)
        if values[0] <= 1e-8 or values[1] <= 1e-6 * values[0]:
            raise ValueError("Degenerate AGX wrist/MCP palm plane")
        forward = points[9] - points[0]
        normal = vectors[-1]
        if np.linalg.norm(forward - normal * (normal @ forward)) <= 1e-6:
            raise ValueError("Degenerate AGX palm longitudinal axis")
        return sample

    @staticmethod
    def landmarks(sample):
        """Canonical 21-point order; no dependence on incoming SDK name order."""
        return np.stack([sample.points[name] for name in KEYPOINTS])
