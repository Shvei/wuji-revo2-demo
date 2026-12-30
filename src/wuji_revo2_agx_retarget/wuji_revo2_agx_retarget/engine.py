"""Optional AGX solver, isolated from the existing retargeter and CAN transport."""

from dataclasses import dataclass, replace
import json
from pathlib import Path

import numpy as np
import yaml

from wuji_revo2_retarget.wuji_input import positive

from .input_adapter import WujiSkeletonAdapter
from .output_mapping import Revo2JointMapper
from .pinch_diagnostics import PinchDiagnostics

VENDOR_ROOT = Path(__file__).resolve().parent / "_vendor/agx_retargeting"


@dataclass(frozen=True)
class AgxTarget:
    positions: np.ndarray
    diagnostics: dict


class AgxEngine:
    def __init__(self, side, *, model_config="", optimizer_config="", solver_backend="proxqp",
                 input_scale=1.0, require_convergence=False):
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        if solver_backend not in ("proxqp", "dogbox"):
            raise ValueError("agx_solver_backend must be proxqp or dogbox")
        scale = positive(input_scale, "agx_input_scale")
        try:
            from ._vendor.agx_retargeting.core import HandConfig, Retargeter
            from ._vendor.agx_retargeting.types import HandInput, KEYPOINT_NAMES
        except (ImportError, OSError) as exc:
            raise RuntimeError(
                "AGX numerical dependencies are unavailable or incompatible. Run "
                "scripts/setup_agx.sh, then use retarget_backend:=agx "
                "agx_python:=/absolute/path/to/.venv-agx/bin/python. "
                "The existing current backend needs none of these dependencies."
            ) from exc
        from wuji_revo2_retarget.wuji_input import KEYPOINTS
        if tuple(KEYPOINT_NAMES) != tuple(KEYPOINTS):
            raise RuntimeError("Vendored AGX and Wuji keypoint orders disagree")
        profile = HandConfig.load(model_config or VENDOR_ROOT / "config/revo2_params.yaml", side)
        profile = replace(profile, scale=positive(profile.scale * scale, "AGX model scale"))
        with Path(optimizer_config or VENDOR_ROOT / "config/optimizer_params.yaml").open() as stream:
            params = yaml.safe_load(stream)
        params["solver"]["backend"] = solver_backend
        self.solver = Retargeter(profile, params)
        self.mapper = Revo2JointMapper(self.solver.hand, side)
        self.pinch_diagnostics = PinchDiagnostics(self.solver)
        self._hand_input = HandInput
        self.side = side
        self.require_convergence = bool(require_convergence)
        self.reset()

    def reset(self):
        self.solver.reset()
        self.origin_ns = None
        self.last_stamp_ns = None

    def solve(self, sample):
        if self.last_stamp_ns is not None and sample.stamp_ns <= self.last_stamp_ns:
            raise ValueError("AGX source timestamps must increase")
        if self.origin_ns is None:
            self.origin_ns = sample.stamp_ns
        # Relative seconds avoid epoch-float precision loss; outgoing ROS stamps
        # remain the exact source nanoseconds, never the solver's relative time.
        frame = self._hand_input(
            WujiSkeletonAdapter.landmarks(sample), self.side,
            (sample.stamp_ns - self.origin_ns) / 1e9, frame_id=f"{self.side[0]}_wrist",
        )
        result = self.solver.step(frame)
        if result is None or int(result.status) < 0:
            raise ValueError("AGX produced no usable solution")
        if self.require_convergence and not result.success:
            raise ValueError("AGX did not converge within its solver budget")
        positions = self.mapper.convert(result.q_output)
        self.last_stamp_ns = sample.stamp_ns
        diagnostics = {
            "backend": "agx", "solver": type(self.solver.optimizer).__name__,
            "source_stamp_ns": sample.stamp_ns, "converged": bool(result.success),
            "status": int(result.status), "nfev": int(result.nfev), "cost": float(result.cost),
            "pipeline_ms": float(result.pipeline_ms),
            "initialization_ms": float(result.initialization_ms),
            "model_joint_names": list(self.solver.hand.joint_names),
            "model_q_output_rad": result.q_output.tolist(),
            "target_joint_names": list(self.mapper.names),
            "target_rad": positions.tolist(),
            "raw_fit": result.raw_fit, "output_fit": result.output_fit,
        }
        # Observation must not invalidate an otherwise usable original solution.
        # The node's existing source-age check still covers total callback time.
        try:
            pinch = self.pinch_diagnostics.measure(frame, result.q_output)
            # Also validate the observation before including it in the ROS JSON.
            json.dumps(pinch, allow_nan=False)
            diagnostics["pinch"] = pinch
        except Exception as exc:
            diagnostics["pinch_diagnostics_error"] = str(exc)
        return AgxTarget(positions, diagnostics)
