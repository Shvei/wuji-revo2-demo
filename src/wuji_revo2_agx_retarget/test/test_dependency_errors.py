import builtins

import pytest

from wuji_revo2_agx_retarget.engine import AgxEngine


@pytest.mark.parametrize("side, backend, scale", [("wrong", "proxqp", 1.), ("right", "wrong", 1.), ("right", "proxqp", 0.)])
def test_invalid_options_fail_before_loading_optional_dependencies(side, backend, scale):
    with pytest.raises(ValueError):
        AgxEngine(side, solver_backend=backend, input_scale=scale)


def test_optional_dependency_failure_has_actionable_error_and_no_fallback(monkeypatch):
    original = builtins.__import__

    def fail_vendor(name, *args, **kwargs):
        if "_vendor.agx_retargeting" in name:
            raise ImportError("missing native solver")
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", fail_vendor)
    with pytest.raises(RuntimeError, match="setup_agx.sh"):
        AgxEngine("right")
