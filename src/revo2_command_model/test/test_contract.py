import numpy as np
import pytest
from revo2_command_model.contract import Mapping, check_age
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS


def test_reversed_thumb_channel_and_separate_limits():
    m = Mapping([0.0] * 6, LIMITS, [25, 0, 0, 0, 0, 0], [5, 20, 25, 30, 35, 40])
    np.testing.assert_allclose(m.convert(np.array(LIMITS) * 0.5), [15, 10, 12.5, 15, 17.5, 20])
    for bad in ([0] * 5, [-0.1] * 6, [float("nan")] * 6, [100] * 6):
        with pytest.raises(ValueError):
            m.convert(bad)


def test_external_target_one_ulp_outside_is_still_rejected_with_joint_details():
    m = Mapping([0.] * 6, LIMITS, [0.] * 6, [100.] * 6)
    q = np.array(LIMITS)
    q[1] = np.nextafter(q[1], np.inf)
    q[2] = -0.01
    with pytest.raises(ValueError) as exc:
        m.convert(q)
    assert f"thumb_base={float(q[1])!r} (allowed 0..1.5184 rad)" in str(exc.value)
    assert "index_finger=-0.01" in str(exc.value)
    assert "thumb_tip=" not in str(exc.value)


@pytest.mark.parametrize("stamp", [0, 1, 2_000_000_000])
def test_missing_stale_future(stamp):
    with pytest.raises(ValueError):
        check_age(stamp, 1_000_000_000)
