#!/usr/bin/python3
"""Generate joint_thumb vectors by executing upstream pure functions only (no imports/ROS/SDK)."""
import argparse
import ast
import hashlib
import json
from pathlib import Path

import numpy as np


def literal_assignment(tree, name):
    for item in tree.body:
        if isinstance(item, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in item.targets):
            return ast.literal_eval(item.value)
    raise ValueError(f"Missing literal {name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference_repo', type=Path)
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1] / 'src/wuji_revo2_retarget/test/data/joint_thumb_reference.json')
    args = parser.parse_args()
    pkg = args.reference_repo / 'src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget'
    source = pkg / 'retargeters/joint_thumb_retargeter.py'
    tree = ast.parse(source.read_text())
    names = {'_positive_ergonomics', '_signed_ergonomics', '_normalized_signed_angle',
             '_normalized_positive_angle', '_thumb_targets_from_ergonomics'}
    funcs = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
    if len(funcs) != len(names):
        raise ValueError('Upstream pure-function layout has changed')
    limits = literal_assignment(ast.parse((pkg / 'revo2_joints.py').read_text()), 'REVO2_JOINT_LIMITS_RAD')
    params = literal_assignment(tree, 'DEFAULT_JOINT_THUMB_PARAMS')
    params.update(literal_assignment(ast.parse((pkg / 'retargeters/revo3_thumb_retargeter.py').read_text()), 'DEFAULT_REVO3_PARAMS'))
    env = {'np': np, 'REVO2_JOINT_LIMITS_RAD': limits}
    exec(compile(ast.Module(body=funcs, type_ignores=[]), str(source), 'exec'), env)
    cases = []
    inputs = [[0, 0, 0, 0, 0], [30, 20, 0, 50, 0], [45, 0, 0, 52, 1],
              [-20, -10, 0, -20, -5], [60, 100, 0, 100, 100]]
    for overrides in ({}, {'thumb_mcp_scale': 1., 'thumb_cmp_scale': 1.2, 'thumb_prox_range_deg': 60.,
                           'thumb_prox_mcp_weight': .15, 'thumb_prox_pip_weight': .60, 'thumb_prox_dip_weight': .25},
                          {'thumb_meta_sign': -1., 'thumb_meta_zero_deg': 5., 'thumb_mcp_offset_deg': -8.}):
        p = params | overrides
        for angles in inputs:
            # Adapt Wuji CMC-flex/MCP/IP to the reference's three positive flexion inputs.
            ergonomics = dict(zip(('ThumbMCPSpread', 'ThumbMCPStretch', 'ThumbPIPStretch', 'ThumbDIPStretch'),
                                  (angles[0], angles[1], angles[3], angles[4])))
            cases.append(dict(wuji_angles_deg=angles, reference_params=p,
                              expected=env['_thumb_targets_from_ergonomics'](ergonomics, p)))
    args.output.write_text(json.dumps(dict(source='joint_thumb_retargeter.py pure functions',
                                          source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(), cases=cases), indent=2) + '\n')
    print(args.output)


if __name__ == '__main__':
    main()
