"""Optional oracle: regenerate golden trajectories with the original full URDF + MuJoCo."""

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "reference", type=Path, help="Revo-Retargeting working tree including wuji_input.py"
    )
    pkg = parser.parse_args().reference / "src/brainco_capabilities/manus_revo2_retarget"
    sys.path.insert(0, str(pkg))
    from manus_revo2_retarget.retargeters import RetargeterRegistry
    from manus_revo2_retarget.wuji_input import JointTargetFilter

    config = pkg / "manus_revo2_retarget/brainco_hand/brainco.yml"
    runtime = yaml.safe_load((pkg / "config/retarget.yaml").read_text())
    result = {}
    for side in ("left", "right"):
        engine = RetargeterRegistry.create(
            "revo3_thumb", config, enabled_sides=[side], use_dex_fallback=False
        )
        engine.apply_calibration({side: runtime["revo3_thumb"][side]})
        filt = JointTargetFilter()
        model = getattr(engine, side + "_model")
        data = mujoco.MjData(model)
        idx = engine._thumb_index_cache[side]
        poses = []
        for k, (flex, meta) in enumerate(((0.12, 0.1), (0.55, 0.65), (0.8, 1.2), (0.25, 0.3))):
            data.qpos[idx["proximal_adr"]] = data.qpos[idx["distal_adr"]] = flex
            data.qpos[idx["metacarpal_adr"]] = meta
            mujoco.mj_forward(model, data)
            mcp = data.xpos[idx["pip_body_id"]].copy() / 1.13
            tip = data.xpos[idx["tip_body_id"]].copy() / 1.13
            normal = np.cross(tip - mcp, [0, 0, 1])
            normal /= np.linalg.norm(normal)
            ip = (mcp + tip) / 2 + normal * np.linalg.norm(tip - mcp) * 0.5 * np.tan(0.5 * flex)
            angles = {
                f"{f}{j}Stretch": 10.0 * (i + k) + v
                for i, f in enumerate(("Index", "Middle", "Ring", "Pinky"))
                for v, j in enumerate(("MCP", "PIP", "DIP"))
            }
            q = engine.retarget_side(
                side,
                [tip, *[[0.0, 0.0, 0.0]] * 4],
                thumb_dip_pos=ip,
                thumb_pip_pos=mcp,
                ergonomics=angles,
            )
            poses.append(
                dict(
                    mcp=mcp.tolist(),
                    ip=ip.tolist(),
                    tip=tip.tolist(),
                    expected=filt.update(q).tolist(),
                )
            )
        result[side] = poses
    out = Path(__file__).resolve().parents[1] / "src/wuji_revo2_retarget/test/data/reference.json"
    out.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
