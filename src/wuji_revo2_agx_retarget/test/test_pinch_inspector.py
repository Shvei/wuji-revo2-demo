"""Pure aggregation and mocked ROS subscriptions; no hardware or actuators."""

import json
import math
import sys
from types import ModuleType
from unittest.mock import Mock

import pytest

from wuji_revo2_agx_retarget.pinch_inspector import main, summarize


def event(kind, **data):
    return {"elapsed_s": 0., "kind": kind, "data": data}


def test_separate_model_and_filtered_following_statistics():
    pair = {"source_distance_m": .02, "target_distance_m": .02,
            "model_output_distance_m": .03, "vector_error_m": .012, "activation": .88}
    events = [event("retarget", pinch={"pairs": {"index": pair}, "near_model_limits": {"right_index_proximal_joint": "upper"}},
                    converged=True, pipeline_ms=4),
              event("bridge", armed=True, active_mask=[True] * 6, pd_error_rad=[math.radians(2)] * 6),
              event("bridge", armed=False, active_mask=[True] * 6, pd_error_rad=[99.] * 6),
              event("bridge", armed=True, active_mask=[False] * 6, pd_error_rad=[99.] * 6)]
    summary = summarize(events, "index")
    assert summary["pair_samples"] == 1
    assert summary["pair_metrics"]["model_output_distance_m"]["median"] == .03
    assert summary["converged_samples"] == 1 and summary["pipeline_median_ms"] == 4
    assert summary["near_model_limit_sample_counts"] == {"right_index_proximal_joint:upper": 1}
    assert summary["pd_filtered_following_error"]["index_finger"]["median_abs_error_deg"] == pytest.approx(2.)
    assert summary["pd_filtered_following_error"]["index_finger"]["samples"] == 1


def test_missing_or_old_diagnostics_do_not_imply_good_tracking():
    summary = summarize([event("retarget", backend="agx"), event("bridge", armed=False, pd_error_rad=None)], "pinky")
    assert summary["pair_samples"] == 0
    assert summary["pair_metrics"]["vector_error_m"] is None
    assert summary["pd_filtered_following_error"]["pinky_finger"]["median_abs_error_deg"] is None
    assert summarize([], "ring")["last_bridge_state"] is None


@pytest.mark.parametrize("seconds", ["nan", "inf", "0", "-1", "301"])
def test_invalid_duration_does_not_initialize_ros(seconds, monkeypatch):
    ros = Mock()
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    with pytest.raises(SystemExit):
        main(["--seconds", seconds])
    ros.init.assert_not_called()


def test_existing_output_is_not_overwritten_or_ros_initialized(tmp_path, monkeypatch):
    path = tmp_path / "capture.json"
    path.write_text("user data")
    ros = Mock()
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    with pytest.raises(FileExistsError):
        main(["--output", str(path)])
    assert path.read_text() == "user data"
    ros.init.assert_not_called()


def test_capture_only_subscribes_and_writes_missing_data_report(tmp_path, monkeypatch, capsys):
    # No real DDS needed here: no publishers, SDK imports or ROS services exist.
    ros = ModuleType("rclpy")
    ros.init, ros.try_shutdown, ros.spin_once = Mock(), Mock(), Mock()
    ros.ok = Mock(return_value=False)
    ros_node = ModuleType("rclpy.node")
    node = Mock()
    ros_node.Node = Mock(return_value=node)
    qos = ModuleType("rclpy.qos")
    qos.qos_profile_sensor_data = object()
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    monkeypatch.setitem(sys.modules, "rclpy.node", ros_node)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    output = tmp_path / "capture.json"
    assert main(["--seconds", ".01", "--side", "left", "--output", str(output)]) == 2
    assert node.create_subscription.call_count == 2
    topics = [call.args[1] for call in node.create_subscription.call_args_list]
    assert topics == ["/revo2_demo/live/left/retarget_diagnostics", "/revo2_demo/live/left/bridge/telemetry"]
    node.create_publisher.assert_not_called()
    node.create_client.assert_not_called()
    node.destroy_node.assert_called_once()
    data = json.loads(output.read_text())
    assert data["events"] == [] and data["summary"]["retarget_samples"] == 0
    assert data["captured_at"].endswith("+08:00")
    assert "不能据此判断跟随效果" in capsys.readouterr().out
