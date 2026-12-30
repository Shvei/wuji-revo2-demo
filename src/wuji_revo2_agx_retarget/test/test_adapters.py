from types import SimpleNamespace

import numpy as np
import pytest

from revo2_command_model.contract import Mapping
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS, joint_names_for_side
from wuji_revo2_agx_retarget.input_adapter import WujiSkeletonAdapter
from wuji_revo2_agx_retarget.output_mapping import Revo2JointMapper
from wuji_revo2_retarget.wuji_input import KEYPOINTS, SDK_NAMES


def hand(side="right", permutation=(4, 2, 0, 5, 1, 3)):
    names = joint_names_for_side(side)
    upper = np.array([1.03, 1.57, 1.41, 1.41, 1.41, 1.41])
    indices = np.array(permutation)
    return SimpleNamespace(nq=6, joint_names=tuple(names[i] for i in indices),
                           lower_limits=np.zeros(6), upper_limits=upper[indices])


@pytest.mark.parametrize("side", ["left", "right"])
def test_model_order_and_range_are_mapped_to_unchanged_bridge_contract(side):
    model = hand(side)
    mapper = Revo2JointMapper(model, side)
    values = np.array([0.25, 0.5, 0., 1., 0.75, 0.1])
    q = np.array([values[joint_names_for_side(side).index(n)] for n in model.joint_names]) * model.upper_limits
    target = mapper.convert(q)
    np.testing.assert_allclose(target, values * LIMITS)
    mapping = Mapping([0.] * 6, LIMITS, [0.] * 6, [100.] * 6)
    np.testing.assert_allclose(mapping.convert(target), values * 100)


def test_nonzero_model_lower_limits_and_roundoff_at_endpoints():
    model = hand()
    model.lower_limits = np.full(6, -0.1)
    mapper = Revo2JointMapper(model, "right")
    np.testing.assert_array_equal(mapper.convert(model.lower_limits), np.zeros(6))
    np.testing.assert_array_equal(mapper.convert(model.upper_limits + 1e-12), LIMITS)


@pytest.mark.parametrize("problem", ["wrong_side", "extra_joint", "duplicate_joint", "zero_range", "nan_limit"])
def test_incompatible_models_rejected(problem):
    model = hand()
    if problem == "wrong_side":
        model.joint_names = joint_names_for_side("left")
    elif problem == "extra_joint":
        model.nq = 7
    elif problem == "duplicate_joint":
        model.joint_names = model.joint_names[:-1] + (model.joint_names[0],)
    elif problem == "zero_range":
        model.upper_limits[0] = 0
    else:
        model.lower_limits[0] = np.nan
    with pytest.raises(ValueError):
        Revo2JointMapper(model, "right")


@pytest.mark.parametrize("q", [[0.] * 5, [np.nan] * 6, [np.inf] * 6, [4.] * 6, [-1.] * 6])
def test_bad_solver_output_rejected(q):
    with pytest.raises(ValueError):
        Revo2JointMapper(hand(), "right").convert(q)


def skeleton_points():
    # Anatomical, nondegenerate wrist-local points; no ROS or AGX dependencies.
    points = [[0., 0., 0.]]
    for finger in range(5):
        root = np.array([.045 - .018 * finger, .015, -.035 - .005 * finger])
        for step in range(4):
            points.append((root + np.array([.002 * step, -.002 * step, -.022 * step])).tolist())
    return points


def test_skeleton_names_units_and_source_stamp_are_preserved():
    adapter = WujiSkeletonAdapter("right")
    order = np.arange(21)[::-1]
    points = np.asarray(skeleton_points())
    sample = adapter.skeleton(1_700_000_000_000_000_001, "r_wrist",
                              [SDK_NAMES[i] for i in order], points[order], [1.] * 21)
    assert sample.stamp_ns == 1_700_000_000_000_000_001
    np.testing.assert_array_equal(adapter.landmarks(sample), points)
    assert tuple(sample.points) != tuple(KEYPOINTS)  # incoming order was genuinely reversed


@pytest.mark.parametrize("problem", ["side", "confidence", "missing", "units", "bone", "stamp", "nan"])
def test_invalid_skeleton_is_not_fabricated_or_zero_padded(problem):
    names, points, scores, stamp, frame = list(SDK_NAMES), skeleton_points(), [1.] * 21, 10, "r_wrist"
    if problem == "side":
        frame = "l_wrist"
    elif problem == "confidence":
        scores[3] = 0.01
    elif problem == "missing":
        names = names[:-1]
        points = points[:-1]
    elif problem == "units":
        points = np.asarray(points) * 1000
    elif problem == "bone":
        points[2] = points[1]
    elif problem == "stamp":
        stamp = 0
    else:
        points[3][0] = np.nan
    with pytest.raises(ValueError):
        WujiSkeletonAdapter("right").skeleton(stamp, frame, names, points, scores)
