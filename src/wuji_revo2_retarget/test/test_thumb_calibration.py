"""Calibration grid is checked against an independent scalar reference loop."""
from dataclasses import replace

import numpy as np
import pytest
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS
from wuji_revo2_retarget.thumb_calibration import POSE_ORDER, REFERENCE_ANCHORS, calibrate_poses, fit_affine
from wuji_revo2_retarget.thumb_mapping import ThumbMapping


def scalar_reference_fit(x, y):
    best = None
    for a in np.linspace(.5, 1.6, 111):
        for b in np.linspace(-.35, .35, 141):
            residual = np.clip(a * x + b, 0., 1.) - y
            loss = float(np.mean(residual * residual) + .1 * ((a - 1.) ** 2 + b * b))
            if best is None or loss < best['loss']:
                best = dict(a=float(a), b=float(b), loss=loss, rmse=float(np.sqrt(np.mean(residual * residual))))
    return best


def test_affine_fit_matches_reference_grid_including_clipping_and_regularization():
    x, y = np.array([.04, .2, .75, 1.]), np.array([.12, .18, .72, .90])
    assert fit_affine(x, y) == scalar_reference_fit(x, y)


def observations():
    times = np.arange(0., 8., .1)
    angles = np.vstack([np.tile(np.deg2rad([a, 0., 0., b, 0.]), (20, 1))
                        for a, b in [(5., 5.), (35., 10.), (30., 50.), (10., 85.)]])
    intervals = {name: (2. * i, 2. * i + 1.9) for i, name in enumerate(POSE_ORDER)}
    return times, angles, intervals


def test_four_pose_fit_converts_affine_to_runtime_angles_and_does_not_mutate_inputs():
    t, angles, intervals = observations()
    original = ThumbMapping()
    before = angles.copy()
    changes, report = calibrate_poses(t, angles, intervals, original, REFERENCE_ANCHORS)
    calibrated = replace(original, **changes)
    for i, key in enumerate(('flexion_fit', 'root_fit')):
        fit = report[key]
        for a in angles:
            expected = np.clip(fit['a'] * original.normalized(a)[i] + fit['b'], 0., 1.) * LIMITS[i]
            assert calibrated.targets(a)[i] == pytest.approx(expected, abs=1e-15)
    np.testing.assert_array_equal(before, angles)
    assert original.thumb_mcp_scale == 1.
    assert set(changes) == {'thumb_mode', 'thumb_mcp_scale', 'thumb_mcp_offset_deg', 'thumb_cmp_scale', 'thumb_cmp_offset_deg'}


@pytest.mark.parametrize('kind', ['missing', 'empty', 'overlap', 'reverse', 'bad_anchor', 'nan'])
def test_operator_intervals_and_anchors_must_be_explicit_and_valid(kind):
    t, angles, intervals = observations()
    anchors = dict(REFERENCE_ANCHORS)
    if kind == 'missing':
        intervals.pop('pinch')
    elif kind == 'empty':
        intervals['flex'] = (20., 21.)
    elif kind == 'overlap':
        intervals['pinch'] = (3., 5.)
    elif kind == 'reverse':
        intervals['open'] = (2., 1.)
    elif kind == 'bad_anchor':
        anchors['pinch'] = (1.5, .5)
    else:
        angles[0, 0] = np.nan
    with pytest.raises(ValueError):
        calibrate_poses(t, angles, intervals, ThumbMapping(), anchors)
