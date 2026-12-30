"""Generate angular velocity test vectors from Revo-Retargeting, without a ROS node or bus."""
import argparse
import json
from pathlib import Path
import sys
from types import MethodType, SimpleNamespace

import numpy as np
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference_repo', type=Path)
    args = parser.parse_args()
    package = args.reference_repo / 'src/brainco_capabilities/manus_revo2_retarget'
    sys.path.insert(0, str(package))
    from manus_revo2_retarget.teleop_controller_node import Revo2TeleopController as Reference

    config = yaml.safe_load((package / 'config/teleop_controller.yaml').read_text())['revo2_teleop_controller']['ros__parameters']
    # Bind only the upstream numerical methods to a data object. The sole publisher
    # writes to a list; no rclpy.init(), node, SDK, ROS graph or hardware transport.
    traces = []
    frames = [([0.]*6, [0.]*6), ([.015, .04, .01, .07, .02, .085], [0.]*6),
              ([.09, .075, .085, .12, .13, .22], [.06, .1, .02, .18, .04, .12]),
              ([1., 1.4, 1.3, 1.15, 1.33, 1.2], [0.]*6),
              ([1., 1.4, 1.3, 1.15, 1.33, 1.2], [0.]*6),
              ([0.]*6, [.95, 1.31, 1.35, 1.2, 1.1, 1.22]),
              ([.013, .04, .042, .07, .10, .08], [.01, .04, .045, .06, .10, .08]),
              ([.06, .10, .064, .09, .11, .1], [.03, .015, .06, .09, .03, .1])]
    for overrides in ({}, {'velocity_kd': 0.15, 'thumb_velocity_min': .45, 'ring_velocity_min': .4,
                           'velocity_slew_rate': .35}):
        ctl = SimpleNamespace(**config['pd_velocity'])
        for name, value in overrides.items():
            setattr(ctl, name, value)
        for key, value in config['target_filter'].items():
            setattr(ctl, 'target_filter_' + key, value)
        ctl.four_finger_extension_joints = tuple(map(int, ctl.four_finger_extension_joints.split(',')))
        ctl.pd_derivative_alpha = ctl.derivative_alpha
        ctl.velocity_zero_epsilon = min(.002, max(1e-6, ctl.velocity_max*.001))
        ctl.target_timeout = ctl.feedback_timeout = .3
        ctl._filtered_target = MethodType(Reference._filtered_target, ctl)
        ctl._update_target_velocity = MethodType(Reference._update_target_velocity, ctl)
        output = []
        ctl._publisher = lambda _: SimpleNamespace(publish=lambda msg: output.append(list(msg.data)))
        state = Reference._make_side_state()
        state.target_ready = state.feedback_ready = True
        for i, (target, actual) in enumerate(frames):
            now = 10.0 + i * .01
            state.target_position, state.actual_position = np.asarray(target), np.asarray(actual)
            state.target_time = state.feedback_time = now
            Reference._publish_side(ctl, 'right', state, now)
        traces.append({'overrides': overrides, 'commands_rad_s': output})
    dest = Path(__file__).resolve().parents[1] / 'src/revo2_pyagx_bridge/test/data/speed_reference.json'
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(json.dumps({'frames_rad': frames, 'traces': traces}, separators=(',', ':')) + '\n')


if __name__ == '__main__':
    main()
