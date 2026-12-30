#!/usr/bin/python3
"""只读 SQLite ROS bag，按手工指定的四姿态区间生成完整配置副本；不回放、不控制电机。"""

import argparse
from dataclasses import replace
import json
from pathlib import Path
import sqlite3

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from wuji_msgs.msg import HandJointAngles
from wuji_revo2_retarget.thumb_calibration import REFERENCE_ANCHORS, calibrate_poses
from wuji_revo2_retarget.thumb_mapping import THUMB_DEFAULTS, ThumbMapping
from wuji_revo2_retarget.wuji_input import WujiInputAdapter

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "src/wuji_revo2_bringup/config/demo.yaml"


def read_thumb_bag(path, topic, side, min_confidence):
    """Read only recorded angle messages; never create a ROS node or publisher."""
    files = [path] if path.is_file() and path.suffix == ".db3" else sorted(path.rglob("*.db3"))
    if not files:
        raise ValueError("没有找到 SQLite .db3 文件；此脚本不支持 MCAP")
    rows, starts = [], []
    adapter = WujiInputAdapter(side, min_confidence=min_confidence)
    for file in files:
        with sqlite3.connect(file.resolve().as_uri() + "?mode=ro", uri=True) as db:
            first = db.execute("SELECT min(timestamp) FROM messages").fetchone()[0]
            if first is not None:
                starts.append(first)
            match = db.execute("SELECT id,type FROM topics WHERE name=?", (topic,)).fetchone()
            if match is None:
                continue
            if match[1] != "wuji_msgs/msg/HandJointAngles":
                raise ValueError(f"{topic}: 需要 wuji_msgs/msg/HandJointAngles，不是 {match[1]}")
            for ts, data in db.execute("SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id", (match[0],)):
                msg = deserialize_message(data, HandJointAngles)
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                fingers = msg.fingers
                sample = adapter.angles(stamp, msg.header.frame_id, [f.name for f in fingers],
                                        [f.angles for f in fingers], [f.confidence for f in fingers])
                rows.append((ts, stamp, sample.thumb_angles_rad))
    if not rows:
        raise ValueError(f"没有找到 {topic} 的角度样本")
    rows.sort(key=lambda row: (row[0], row[1]))
    seen, unique = set(), []
    for row in rows:
        if row[1] not in seen:
            unique.append(row)
            seen.add(row[1])
    return (np.array([(row[0] - min(starts)) / 1e9 for row in unique]),
            np.array([row[2] for row in unique]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--topic", default="/glove/joint_angles")
    parser.add_argument("--side", choices=("right", "left"), default="right")
    for pose in ("open", "rotate", "pinch", "flex"):
        parser.add_argument("--" + pose, nargs=2, type=float, required=True, metavar=("START", "END"), help="相对整个 bag 起点的秒数，使用稳定保持段")
    anchor_group = parser.add_mutually_exclusive_group(required=True)
    anchor_group.add_argument("--anchors", type=Path, help="YAML：四个姿态名各对应 [机器人屈曲比例, 根部比例]，范围 0..1")
    anchor_group.add_argument("--reference-anchors", action="store_true", help="明确选择参考经验锚点；不保证该用户的真机捏合")
    parser.add_argument("--output", type=Path, required=True, help="新完整配置副本 .yaml/.yml；不覆盖已有文件")
    args = parser.parse_args()
    report_path = args.output.with_suffix(".json")
    try:
        if args.output.suffix not in (".yaml", ".yml") or args.output.exists() or report_path.exists():
            raise ValueError("请选择不存在的 .yaml/.yml 输出路径（以及同名 .json 路径）")
        document = yaml.safe_load(args.config.read_text(encoding="utf-8"))
        params = document["/**"]["ros__parameters"]
        values = THUMB_DEFAULTS | {k: v for k, v in params.items() if k in THUMB_DEFAULTS}
        # Do not silently ignore node-specific settings that would override the fit.
        for key, section in document.items():
            if key != "/**" and any(k in THUMB_DEFAULTS for k in section.get("ros__parameters", {})):
                raise ValueError("输入配置含节点专用拇指参数，请先合并成 demo.yaml 的共享参数结构")
        mapping = replace(ThumbMapping(**values), thumb_mode="joint_thumb")
        anchors = REFERENCE_ANCHORS if args.reference_anchors else yaml.safe_load(args.anchors.read_text(encoding="utf-8"))
        if not isinstance(anchors, dict):
            raise ValueError("锚点文件必须是四姿态名称到两项比例的映射")
        times, angles = read_thumb_bag(args.bag, args.topic, args.side, params.get("min_confidence", 0.1))
        intervals = {pose: getattr(args, pose) for pose in ("open", "rotate", "pinch", "flex")}
        changes, report = calibrate_poses(times, angles, intervals, mapping, anchors)
        # Full source config snapshot avoids resetting the operator's speed tuning.
        params.update(vars(mapping))
        params.update(changes)
        report.update(bag=str(args.bag.resolve()), config=str(args.config.resolve()), side=args.side,
                      angle_topic=args.topic, reference_anchors=bool(args.reference_anchors))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as f:
            f.write("# 离线四姿态标定完整配置副本；原 demo.yaml 未改，未发送硬件指令。\n")
            yaml.safe_dump(document, f, allow_unicode=True, sort_keys=False)
        with report_path.open("x", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        print(f"已生成 {args.output} 和 {report_path}；未应用到运行中的节点。")
        print("请先检查报告中的姿态样本/拟合误差；使用 --side 对应的手。标定不改变 SDK 反馈行程或速度参数。")
    except (ValueError, TypeError, KeyError, OSError, sqlite3.Error, yaml.YAMLError) as exc:
        parser.exit(1, f"未标定：{exc}\n")


if __name__ == "__main__":
    main()
