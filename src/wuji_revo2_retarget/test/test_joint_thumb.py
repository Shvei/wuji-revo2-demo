"""Wuji thumb semantics, reference joint_thumb equation and legacy isolation."""
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import pytest
from revo2_command_model.contract import Mapping
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS
from wuji_revo2_retarget.retarget import Retargeter
from wuji_revo2_retarget.thumb_mapping import ThumbMapping
from wuji_revo2_retarget.wuji_input import FINGERS, SkeletonSample, WujiInputAdapter, RetargetSample


def frame(angles_deg=(0., 0., 0., 0., 0.), bend=30.):
    pose = json.loads((Path(__file__).parent / 'data/reference.json').read_text())['right'][0]
    ergonomics = {f'{f}{j}Stretch': bend for f in ('Index', 'Middle', 'Ring', 'Pinky') for j in ('MCP', 'PIP', 'DIP')}
    return RetargetSample(1, [pose['tip'], *[[0., 0., 0.]] * 4], pose['mcp'], pose['ip'],
                          ergonomics, tuple(np.deg2rad(angles_deg)))


def test_adapter_preserves_all_five_raw_thumb_angles_and_pairs_by_source_time():
    adapter = WujiInputAdapter('right')
    arrays = [[.1, -.2, -.3, .4, .5]] + [[.2, .3, .4, .5]] * 4
    angles = adapter.angles(100, 'r_hand_emf_tx', FINGERS, arrays, [1.] * 5)
    arrays[0][3] = 99.  # stored sample is independent of a caller-owned array
    assert angles.thumb_angles_rad == (.1, -.2, -.3, .4, .5)
    points = {f'{finger}_tip': np.array([0., 0., 1.]) for finger in FINGERS}
    points.update(thumb_mcp=np.array([0., 0., .1]), thumb_ip=np.array([0., 0., .2]))
    sample = adapter.combine(SkeletonSample(100, points), angles)
    assert sample.thumb_angles_rad == angles.thumb_angles_rad
    assert sample.ergonomics['IndexMCPStretch'] == pytest.approx(np.rad2deg(.2))
    assert sample.ergonomics['IndexPIPStretch'] == pytest.approx(np.rad2deg(.4))
    with pytest.raises(ValueError, match='source timestamp'):
        adapter.combine(SkeletonSample(101, points), angles)


@pytest.mark.parametrize('slot', [1, 3, 4])
def test_each_positive_flexion_angle_contributes_and_does_not_change_root(slot):
    mapping = ThumbMapping()
    a = np.zeros(5)
    a[slot] = np.deg2rad(50.)
    baseline, bent = mapping.targets(np.zeros(5)), mapping.targets(a)
    assert bent[0] > baseline[0]
    assert bent[1] == baseline[1]
    if slot == 3:
        # MCP-only 50deg -> normalized .50 + reference 6deg offset -> SDK60.
        assert bent[0] / LIMITS[0] * 100 == pytest.approx(60., abs=1e-4)


def test_opposition_is_independent_and_default_full_flex_can_reach_model_limit():
    m = ThumbMapping()
    root = m.targets(np.deg2rad([30, 0, 0, 0, 0]))
    baseline = m.targets(np.zeros(5))
    assert root[0] == baseline[0] and root[1] > baseline[1]
    assert m.targets(np.deg2rad([45, 90, 0, 90, 90]))[0] == LIMITS[0]
    reverse = replace(m, thumb_meta_axis=2, thumb_meta_sign=-1., thumb_meta_zero_deg=5.)
    np.testing.assert_allclose(reverse.normalized(np.deg2rad([0, 0, -40, 0, 0])), [0, 1])


def test_weight_normalization_input_zeros_signs_and_output_offsets():
    m = ThumbMapping(thumb_prox_cmc_weight=0., thumb_prox_mcp_weight=2., thumb_prox_ip_weight=1.,
                     thumb_prox_mcp_sign=-1., thumb_prox_mcp_zero_deg=10., thumb_prox_ip_zero_deg=5.,
                     thumb_prox_zero_deg=2., thumb_prox_range_deg=40., thumb_mcp_scale=.8,
                     thumb_joint_offset_deg=3., thumb_mcp_offset_deg=-1.)
    # MCP=(-20-10)*-1=30, IP=35-5=30; weighted normalized (30-2)/40=.7.
    a = np.deg2rad([0, -100, 0, -20, 35])
    assert m.normalized(a)[0] == pytest.approx(.7)
    assert m.targets(a)[0] == pytest.approx(.7 * LIMITS[0] * .8 + np.deg2rad(2.))
    scaled = replace(m, thumb_prox_mcp_weight=20., thumb_prox_ip_weight=10.)
    np.testing.assert_allclose(m.targets(a), scaled.targets(a), atol=1e-15)
    assert replace(m, thumb_mcp_offset_deg=-1000.).targets(a)[0] == 0.


@pytest.mark.parametrize('changes', [
    {'thumb_mode': 'invalid'}, {'thumb_meta_axis': 3}, {'thumb_meta_axis': True},
    {'thumb_meta_sign': 0.}, {'thumb_prox_mcp_sign': .5}, {'thumb_prox_range_deg': 0.},
    {'thumb_meta_range_deg': -1.}, {'thumb_prox_cmc_weight': -1.},
    {'thumb_prox_cmc_weight': 0., 'thumb_prox_mcp_weight': 0., 'thumb_prox_ip_weight': 0.},
    {'thumb_mcp_scale': -1.}, {'thumb_cmp_offset_deg': float('nan')},
])
def test_invalid_profiles_rejected(changes):
    with pytest.raises(ValueError):
        ThumbMapping(**changes)


@pytest.mark.parametrize('angles', [None, [0.] * 4, [0., 0., 0., np.nan, 0.]])
def test_joint_mode_rejects_missing_or_invalid_thumb_instead_of_silent_fallback(angles):
    with pytest.raises(ValueError):
        ThumbMapping().targets(angles)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_revo2_legacy_name_matches_old_alias_and_preserves_state(side):
    assert ThumbMapping(thumb_mode='revo2_legacy') == ThumbMapping(thumb_mode='revo3_thumb')
    baseline = Retargeter(side)
    renamed = Retargeter(side, ThumbMapping(thumb_mode='revo2_legacy'))
    for i in range(100):
        if i in (30, 70):
            meta = renamed.meta
            tip = renamed.filtered_tip.copy()
            history = renamed.filter.previous.copy()
            alias = 'revo3_thumb' if i == 30 else 'revo2_legacy'
            renamed.configure_thumb(replace(renamed.thumb_mapping, thumb_mode=alias))
            assert renamed.thumb_mapping.thumb_mode == 'revo2_legacy'
            assert renamed.meta == meta
            np.testing.assert_array_equal(renamed.filtered_tip, tip)
            np.testing.assert_array_equal(renamed.filter.previous, history)
        sample = frame((i % 46, 20., 0., i % 90, i % 70), bend=(i * 7) % 100)
        np.testing.assert_array_equal(renamed.solve(sample), baseline.solve(sample))
        np.testing.assert_array_equal(renamed.filter.previous, baseline.filter.previous)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_four_finger_outputs_and_history_are_bit_identical_across_thumb_modes_and_live_changes(side):
    legacy, joint = Retargeter(side), Retargeter(side, ThumbMapping())
    for i in range(100):
        sample = frame((i % 46, 20., 0., i % 90, i % 70), bend=(i * 7) % 100)
        if i == 30:
            joint.configure_thumb(replace(joint.thumb_mapping, thumb_mcp_scale=.55))
        elif i == 50:
            joint.configure_thumb(replace(joint.thumb_mapping, thumb_mode='revo3_thumb'))
        elif i == 70:
            joint.configure_thumb(ThumbMapping())
        np.testing.assert_array_equal(legacy.solve(sample)[2:], joint.solve(sample)[2:])
        np.testing.assert_array_equal(legacy.filter.previous[2:], joint.filter.previous[2:])


def test_held_joint_target_limits_map_to_sdk_without_roundoff_trip():
    engine = Retargeter('right', ThumbMapping())
    mapping = Mapping([0.] * 6, LIMITS, [0.] * 6, [100.] * 6)
    for _ in range(100):
        units = mapping.convert(engine.solve(frame((45., 90., 0., 90., 90.), bend=90.)))
    np.testing.assert_allclose(units, 100., atol=1e-12, rtol=0)


@pytest.mark.parametrize('case', json.loads((Path(__file__).parent / 'data/joint_thumb_reference.json').read_text())['cases'])
def test_matches_independent_upstream_joint_thumb_vectors(case):
    p = case['reference_params']
    m = ThumbMapping(
        thumb_meta_sign=p['thumb_meta_sign'], thumb_meta_zero_deg=p['thumb_meta_zero_deg'],
        thumb_meta_range_deg=p['thumb_meta_range_deg'], thumb_prox_zero_deg=p['thumb_prox_zero_deg'],
        thumb_prox_range_deg=p['thumb_prox_range_deg'],
        thumb_prox_cmc_weight=p['thumb_prox_mcp_weight'], thumb_prox_mcp_weight=p['thumb_prox_pip_weight'],
        thumb_prox_ip_weight=p['thumb_prox_dip_weight'], thumb_mcp_scale=p['thumb_mcp_scale'],
        thumb_cmp_scale=p['thumb_cmp_scale'], thumb_joint_offset_deg=p['thumb_joint_offset_deg'],
        thumb_mcp_offset_deg=p['thumb_mcp_offset_deg'], thumb_cmp_offset_deg=p['thumb_cmp_offset_deg'])
    np.testing.assert_allclose(m.targets(np.deg2rad(case['wuji_angles_deg'])), case['expected'], atol=1e-15, rtol=0)
