#!/usr/bin/env python3
"""Generate offline expected vectors by executing the ORIGINAL AGX checkout.

Run with AGX Python, sourced ROS Humble and workspace Python packages available.
No nodes, device SDK, CAN connections or motion are created.
"""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import yaml
from builtin_interfaces.msg import Time
from wuji_revo2_bringup.mock_glove import messages
from wuji_revo2_retarget.wuji_input import KEYPOINTS, SDK_NAMES
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS, joint_names_for_side


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("upstream", type=Path)
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parents[1] /
                        "src/wuji_revo2_agx_retarget/test/data/agx_reference.json")
    args = parser.parse_args()
    sys.path.insert(0, str(args.upstream.resolve(strict=True)))
    from agx_retargeting.core import HandConfig, Retargeter
    from agx_retargeting.types import HandInput, KEYPOINT_NAMES
    assert tuple(KEYPOINT_NAMES) == tuple(KEYPOINTS)
    output = {}
    for side in ("left", "right"):
        output[side] = {}
        for backend in ("proxqp", "dogbox"):
            config = HandConfig.load(args.upstream / "agx_retargeting/config/revo2_params.yaml", side)
            params = yaml.safe_load((args.upstream / "agx_retargeting/config/optimizer_params.yaml").read_text())
            params["solver"]["backend"] = backend
            solver = Retargeter(config, params)
            names = tuple(solver.hand.joint_names)
            indices = np.array([names.index(name) for name in joint_names_for_side(side)])
            rows = []
            for k in range(4):
                msg, _ = messages(side, Time(sec=100, nanosec=20_000_000 * k), .5 + .1 * k)
                raw = {point.name: [point.pose.position.x, point.pose.position.y, point.pose.position.z]
                       for point in msg.poses}
                points = np.array([raw[name] for name in SDK_NAMES])
                points -= points[0]
                result = solver.step(HandInput(points, side, .02 * k, frame_id=side[0] + "_wrist"))
                lower, upper = solver.hand.lower_limits[indices], solver.hand.upper_limits[indices]
                normalized = np.clip((result.q_output[indices] - lower) / (upper - lower), 0, 1)
                rows.append({"landmarks": points.tolist(), "q_output": result.q_output.tolist(),
                             "target_rad": (normalized * LIMITS).tolist()})
            output[side][backend] = rows
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
