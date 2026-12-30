import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("pinocchio", reason="Optional AGX environment is not installed")
pytest.importorskip("numba")
pytest.importorskip("proxsuite")
pytest.importorskip("quaternion")

from wuji_revo2_agx_retarget.engine import AgxEngine
from wuji_revo2_retarget.wuji_input import KEYPOINTS, SkeletonSample


@pytest.fixture(scope="module")
def engines():
    return {(side, backend): AgxEngine(side, solver_backend=backend)
            for side in ("left", "right") for backend in ("proxqp", "dogbox")}


def samples():
    path = Path(__file__).parent / "data/agx_reference.json"
    return json.loads(path.read_text())


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("backend", ["proxqp", "dogbox"])
def test_matches_independent_upstream_solver_trajectory(engines, side, backend):
    engine = engines[side, backend]
    engine.reset()
    data = samples()
    for k, record in enumerate(data[side][backend]):
        stamp = 1_700_000_000_000_000_001 + 20_000_000 * k
        sample = SkeletonSample(stamp, dict(zip(KEYPOINTS, np.asarray(record["landmarks"]))))
        target = engine.solve(sample)
        np.testing.assert_allclose(target.diagnostics["model_q_output_rad"], record["q_output"], atol=1e-7, rtol=0)
        np.testing.assert_allclose(target.positions, record["target_rad"], atol=1e-7, rtol=0)
        assert target.diagnostics["source_stamp_ns"] == stamp
        assert np.isfinite(target.positions).all()
    assert engine.origin_ns == 1_700_000_000_000_000_001


def test_repeated_source_timestamp_is_rejected_and_reset_clears_time_origin(engines):
    engine = engines["right", "proxqp"]
    engine.reset()
    record = samples()["right"]["proxqp"][0]
    sample = SkeletonSample(100, dict(zip(KEYPOINTS, np.asarray(record["landmarks"]))))
    target = engine.solve(sample)
    with pytest.raises(ValueError, match="timestamps"):
        engine.solve(sample)
    engine.reset()
    np.testing.assert_allclose(engine.solve(sample).positions, target.positions, atol=1e-7)


def test_strict_convergence_rejects_budget_exhaustion(monkeypatch, engines):
    from types import SimpleNamespace
    engine = engines["right", "proxqp"]
    engine.reset()
    engine.require_convergence = True
    monkeypatch.setattr(engine.solver, "step", lambda _: SimpleNamespace(status=0, success=False))
    record = samples()["right"]["proxqp"][0]
    sample = SkeletonSample(100, dict(zip(KEYPOINTS, np.asarray(record["landmarks"]))))
    try:
        with pytest.raises(ValueError, match="converge"):
            engine.solve(sample)
    finally:
        engine.require_convergence = False
        engine.reset()


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("backend", ["proxqp", "dogbox"])
def test_per_pair_observation_matches_original_aggregate_fit(engines, side, backend):
    engine = engines[side, backend]
    engine.reset()
    record = samples()[side][backend][0]
    points = np.asarray(record["landmarks"])
    target = engine.solve(SkeletonSample(100, dict(zip(KEYPOINTS, points))))
    pinch = target.diagnostics["pinch"]
    assert not pinch["model_distance_is_physical_pad_gap"]
    assert pinch["activation_center_distance_m"] == .04
    assert pinch["task"] == "scaled_human_tip_relative_vector"
    errors = []
    for i, (finger, pair) in enumerate(pinch["pairs"].items()):
        assert finger == ("index", "middle", "ring", "pinky")[i]
        expected = np.linalg.norm(points[(i + 2) * 4] - points[4])
        assert pair["source_distance_m"] == pytest.approx(expected)
        assert pair["target_distance_m"] == pytest.approx(expected * pinch["input_scale"])
        assert 0 <= pair["activation"] <= 1
        assert pair["vector_error_m"] == pytest.approx(np.linalg.norm(
            np.array(pair["model_output_vector_m"]) - pair["target_vector_m"]))
        errors.append(pair["vector_error_m"])
    assert np.sqrt(np.mean(np.square(errors))) == pytest.approx(target.diagnostics["output_fit"]["pinch_rms_m"], abs=1e-10)
    np.testing.assert_allclose(target.positions, record["target_rad"], atol=1e-7, rtol=0)
    json.dumps(target.diagnostics, allow_nan=False)


def test_failed_observation_does_not_change_valid_motion_target(monkeypatch, engines):
    engine = engines["right", "proxqp"]
    engine.reset()
    record = samples()["right"]["proxqp"][0]
    sample = SkeletonSample(100, dict(zip(KEYPOINTS, np.asarray(record["landmarks"]))))
    expected = engine.solve(sample).positions.copy()
    engine.reset()
    def fail(*args):
        raise RuntimeError("observation unavailable")
    monkeypatch.setattr(engine.pinch_diagnostics, "measure", fail)
    target = engine.solve(sample)
    np.testing.assert_array_equal(target.positions, expected)
    assert target.diagnostics["pinch_diagnostics_error"] == "observation unavailable"
    assert "pinch" not in target.diagnostics
