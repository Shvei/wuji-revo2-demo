import json
from pathlib import Path

import numpy as np
import pytest
from revo2_command_model.contract import Mapping
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS
from wuji_revo2_retarget.retarget import Retargeter
from wuji_revo2_retarget.wuji_input import RetargetSample


@pytest.mark.parametrize("side", ["left", "right"])
def test_matches_full_reference_urdf_and_mujoco_trajectory(side):
    poses = json.loads((Path(__file__).parent / "data/reference.json").read_text())[side]
    engine = Retargeter(side)
    for k, p in enumerate(poses):
        angles = {
            f"{f}{j}Stretch": 10.0 * (i + k) + v
            for i, f in enumerate(("Index", "Middle", "Ring", "Pinky"))
            for v, j in enumerate(("MCP", "PIP", "DIP"))
        }
        frame = RetargetSample(k + 1, [p["tip"], *[[0.0, 0.0, 0.0]] * 4], p["mcp"], p["ip"], angles)
        np.testing.assert_allclose(engine.solve(frame), p["expected"], atol=1e-8, rtol=0)


@pytest.mark.parametrize("side", ["left", "right"])
def test_held_thumb_pose_at_model_limit_is_never_rejected(side):
    # Holding the third reference pose saturates thumb_base. Before the fix the
    # EMA produced 1.5184000000000002 on frame 59, tripping Mapping.convert.
    pose = json.loads((Path(__file__).parent / "data/reference.json").read_text())[side][2]
    angles = {f"{f}{j}Stretch": 90.0 for f in ("Index", "Middle", "Ring", "Pinky")
              for j in ("MCP", "PIP", "DIP")}
    engine = Retargeter(side)
    mapping = Mapping([0.] * 6, LIMITS, [0.] * 6, [100.] * 6)
    for k in range(100):
        frame = RetargetSample(k + 1, [pose["tip"], *[[0., 0., 0.]] * 4], pose["mcp"], pose["ip"], angles)
        units = mapping.convert(engine.solve(frame))
    np.testing.assert_allclose(units[1:], 100., atol=1e-12, rtol=0)
