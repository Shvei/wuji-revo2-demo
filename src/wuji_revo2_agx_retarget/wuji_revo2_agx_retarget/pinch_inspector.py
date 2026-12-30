"""Passive finite-duration ROS capture. Never constructs a robot or publisher."""

import argparse
from collections import Counter
from datetime import datetime
import json
import math
from pathlib import Path
from statistics import median
import time
from zoneinfo import ZoneInfo

from .pinch_diagnostics import FINGERS


CHANNELS = ("thumb_tip", "thumb_base", "index_finger", "middle_finger", "ring_finger", "pinky_finger")


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def summarize(events, finger):
    """Report retarget and PD observations separately; no unsynchronized join."""
    diagnostics = [e["data"] for e in events if e["kind"] == "retarget"]
    telemetry = [e["data"] for e in events if e["kind"] == "bridge"]
    pair_samples = [d["pinch"]["pairs"][finger] for d in diagnostics
                    if isinstance(d.get("pinch"), dict)
                    and isinstance(d["pinch"].get("pairs"), dict)
                    and isinstance(d["pinch"]["pairs"].get(finger), dict)]
    pair_summary = {}
    for field in ("source_distance_m", "target_distance_m", "model_output_distance_m", "vector_error_m", "activation"):
        values = [p[field] for p in pair_samples if finite(p.get(field))]
        pair_summary[field] = None if not values else {"median": median(values), "min": min(values), "max": max(values)}
    pd_summary = {}
    for channel in ("thumb_tip", "thumb_base", f"{finger}_finger"):
        index = CHANNELS.index(channel)
        values = []
        for t in telemetry:
            error, active = t.get("pd_error_rad"), t.get("active_mask")
            if (t.get("armed") is True and isinstance(error, list) and len(error) == 6
                    and isinstance(active, list) and len(active) == 6 and active[index] is True
                    and finite(error[index])):
                values.append(abs(math.degrees(error[index])))
        pd_summary[channel] = {"samples": len(values), "median_abs_error_deg": median(values) if values else None,
                               "max_abs_error_deg": max(values) if values else None}
    limits = Counter()
    for d in diagnostics:
        pinch = d.get("pinch")
        if isinstance(pinch, dict) and isinstance(pinch.get("near_model_limits"), dict):
            for name, side in pinch["near_model_limits"].items():
                limits[f"{name}:{side}"] += 1
    pipeline_ms = [d["pipeline_ms"] for d in diagnostics if finite(d.get("pipeline_ms"))]
    return {
        "finger": finger, "retarget_samples": len(diagnostics), "pair_samples": len(pair_samples),
        "bridge_samples": len(telemetry), "pair_metrics": pair_summary,
        "converged_samples": sum(d.get("converged") is True for d in diagnostics),
        "pipeline_median_ms": median(pipeline_ms) if pipeline_ms else None,
        "near_model_limit_sample_counts": dict(limits), "pd_filtered_following_error": pd_summary,
        "last_bridge_state": None if not telemetry else
            {k: telemetry[-1].get(k) for k in ("armed", "mode", "active_mask", "fault", "home_phase")},
        "limitations": ["Model landmark distance is not physical pad gap or contact force.",
                        "PD error uses the bridge filtered target, not the raw AGX target.",
                        "Retarget and bridge statistics are not timestamp-paired; hold one stable pose."],
    }


def print_summary(summary):
    print(f"\n拇指—{summary['finger']}：AGX {summary['retarget_samples']} 帧，逐指 {summary['pair_samples']} 帧，bridge {summary['bridge_samples']} 帧")
    for field, label in (("source_distance_m", "人手骨架指尖距离"), ("target_distance_m", "AGX 相对向量目标长度"),
                         ("model_output_distance_m", "模型输出指尖距离"), ("vector_error_m", "模型相对向量拟合误差")):
        values = summary["pair_metrics"][field]
        if values:
            print(f"  {label}：中位 {values['median'] * 1000:.1f} mm（{values['min'] * 1000:.1f}～{values['max'] * 1000:.1f}）")
    activation = summary["pair_metrics"]["activation"]
    if activation:
        print(f"  捏合激活权重：中位 {activation['median']:.3f}")
    if summary["retarget_samples"]:
        print(f"  收敛帧：{summary['converged_samples']}/{summary['retarget_samples']}")
    print("  PD 跟随误差（已使能且激活通道的滤波目标，不是原始 AGX 目标）：")
    for channel, values in summary["pd_filtered_following_error"].items():
        if values["samples"]:
            print(f"    {channel}: 中位 |误差| {values['median_abs_error_deg']:.2f}°，最大 {values['max_abs_error_deg']:.2f}°")
        else:
            print(f"    {channel}: 无有效观测（未使能/通道未激活/无反馈）；不能据此判断跟随效果")
    if not summary["retarget_samples"]:
        print("  未收到 AGX 诊断：检查节点、命名空间、ROS_DOMAIN_ID；采集工具不会启动遥操。")
    elif not summary["pair_samples"]:
        print("  无逐指字段：请在安全停机后重启 AGX 节点以加载新增诊断，或检查 pinch_diagnostics_error。")
    print("注意：模型指尖距离不是实机指腹间隙；请结合实际留缝/错位现象，不要据此自动提高增益或继续挤压。")


def parser():
    p = argparse.ArgumentParser(description="只读采集 AGX 捏合诊断和 bridge telemetry；不会使能、回零或发布运动指令。")
    p.add_argument("--finger", choices=FINGERS, default="index", help="与拇指对捏的手指，默认 index")
    p.add_argument("--side", choices=("right", "left"), default="right")
    p.add_argument("--seconds", type=float, default=15.0, help="采集时长 0～300 秒（不含 0），默认 15")
    p.add_argument("--namespace", help="默认 /revo2_demo/live/<side>；预览用 /revo2_demo/preview/<side>")
    p.add_argument("--output", help="JSON 文件；默认 bags/agx_pinch_<本地时间>.json，不覆盖已有文件")
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 300:
        p.error("--seconds 必须是 0～300 的有限正数")
    namespace = (args.namespace or f"/revo2_demo/live/{args.side}").rstrip("/")
    if not namespace.startswith("/") or namespace == "" or any(c.isspace() for c in namespace):
        p.error("--namespace 必须是非空绝对 ROS 命名空间")
    captured_at = datetime.now(ZoneInfo("Asia/Shanghai"))
    output = Path(args.output or f"bags/agx_pinch_{captured_at:%Y%m%d_%H%M%S_%f}.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    # Reserve the file before subscribing; never overwrite a user's capture.
    with output.open("x", encoding="utf-8") as stream:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        events, errors = [], Counter()
        started = time.monotonic()

        def receive(kind, msg):
            try:
                data = json.loads(msg.data)
                if not isinstance(data, dict):
                    raise ValueError("Expected JSON object")
                json.dumps(data, allow_nan=False)
            except (ValueError, TypeError):
                errors[kind] += 1
                return
            if len(events) < 40000:
                events.append({"elapsed_s": time.monotonic() - started, "kind": kind, "data": data})
            else:
                errors["event_limit"] += 1

        rclpy.init(args=[])
        node = Node("agx_pinch_inspector")
        try:
            node.create_subscription(String, namespace + "/retarget_diagnostics", lambda msg: receive("retarget", msg), qos_profile_sensor_data)
            node.create_subscription(String, namespace + "/bridge/telemetry", lambda msg: receive("bridge", msg), qos_profile_sensor_data)
            print(f"只读采集 {namespace}，{args.seconds:g} 秒。请保持同一个捏合姿态；不需要为采集而使能设备。", flush=True)
            started = time.monotonic()
            deadline = started + args.seconds
            try:
                while rclpy.ok() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
            except KeyboardInterrupt:
                pass
            except Exception:
                # rclpy's SIGINT handler may shut the context down and surface
                # ExternalShutdownException instead of KeyboardInterrupt.
                if rclpy.ok():
                    raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
        summary = summarize(events, args.finger)
        json.dump({"schema_version": 1, "captured_at": captured_at.isoformat(), "namespace": namespace, "side": args.side,
                   "duration_s": time.monotonic() - started, "parse_or_limit_errors": dict(errors),
                   "summary": summary, "events": events}, stream, ensure_ascii=False, indent=2, allow_nan=False)
    print_summary(summary)
    print(f"采集文件：{output.resolve()}")
    return 0 if summary["pair_samples"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
