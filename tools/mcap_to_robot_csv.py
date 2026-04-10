#!/usr/bin/env python3
"""Parse ROS 2 MCAP data offline and export aligned robot data to CSV.

This script uses the rosbags library (Ternaris) and does not require a sourced
ROS 2 environment.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Iterable

try:
    import pandas as pd
except ImportError as exc:  # pragma: no cover - import guard for runtime
    raise SystemExit(
        "Missing dependency 'pandas'. Install with: pip install pandas rosbags"
    ) from exc

try:
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
except ImportError as exc:  # pragma: no cover - import guard for runtime
    raise SystemExit(
        "Missing dependency 'rosbags'. Install with: pip install rosbags pandas"
    ) from exc


DEFAULT_IMU_TOPIC = "/humanoid/imu"
DEFAULT_JOINT_TOPIC = "/humanoid/joint_states"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Parse ROS 2 MCAP bag offline and export robot data CSV."
    )
    parser.add_argument(
        "bag_path",
        type=Path,
        help="Path to an .mcap file or a ROS 2 bag directory.",
    )
    parser.add_argument(
        "--imu-topic",
        type=str,
        default=DEFAULT_IMU_TOPIC,
        help=f"IMU topic name (default: {DEFAULT_IMU_TOPIC}).",
    )
    parser.add_argument(
        "--joint-topic",
        type=str,
        default=DEFAULT_JOINT_TOPIC,
        help=f"JointState topic name (default: {DEFAULT_JOINT_TOPIC}).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("robot_data.csv"),
        help="Output CSV path (default: robot_data.csv).",
    )
    parser.add_argument(
        "--tolerance-ms",
        type=float,
        default=5.0,
        help="Nearest-neighbor alignment tolerance in milliseconds (default: 5.0).",
    )
    return parser.parse_args()


def resolve_bag_inputs(bag_path: Path) -> list[Path]:
    bag_path = bag_path.expanduser()

    if not bag_path.exists():
        raise FileNotFoundError(f"Bag path does not exist: {bag_path}")

    if bag_path.is_file():
        return [bag_path]

    metadata_file = bag_path / "metadata.yaml"
    if metadata_file.exists():
        return [bag_path]

    mcap_files = sorted(bag_path.glob("*.mcap"))
    if mcap_files:
        return mcap_files

    raise FileNotFoundError(
        f"No metadata.yaml or .mcap files found in directory: {bag_path}"
    )


def stamp_to_ns(stamp: object) -> int:
    sec = int(getattr(stamp, "sec"))
    nanosec = int(getattr(stamp, "nanosec"))
    return sec * 1_000_000_000 + nanosec


def collect_rows(
    reader: AnyReader,
    connections: Iterable[object],
    imu_topic: str,
    joint_topic: str,
) -> tuple[list[dict], list[dict]]:
    imu_rows: list[dict] = []
    joint_rows: list[dict] = []

    for connection, bag_timestamp_ns, rawdata in reader.messages(connections=connections):
        msg = reader.deserialize(rawdata, connection.msgtype)
        topic = connection.topic

        if topic == imu_topic:
            if hasattr(msg, "header") and hasattr(msg.header, "stamp"):
                ts_ns = stamp_to_ns(msg.header.stamp)
            else:
                ts_ns = int(bag_timestamp_ns)

            imu_rows.append(
                {
                    "timestamp_ns": ts_ns,
                    "imu_linear_acceleration_x": float(msg.linear_acceleration.x),
                    "imu_linear_acceleration_y": float(msg.linear_acceleration.y),
                    "imu_linear_acceleration_z": float(msg.linear_acceleration.z),
                    "imu_angular_velocity_x": float(msg.angular_velocity.x),
                    "imu_angular_velocity_y": float(msg.angular_velocity.y),
                    "imu_angular_velocity_z": float(msg.angular_velocity.z),
                }
            )

        elif topic == joint_topic:
            if hasattr(msg, "header") and hasattr(msg.header, "stamp"):
                ts_ns = stamp_to_ns(msg.header.stamp)
            else:
                ts_ns = int(bag_timestamp_ns)

            joint_rows.append(
                {
                    "timestamp_ns": ts_ns,
                    "joint_positions": json.dumps([float(v) for v in msg.position]),
                }
            )

    return imu_rows, joint_rows


def align_and_merge(
    imu_rows: list[dict],
    joint_rows: list[dict],
    tolerance_ms: float,
    imu_topic: str,
    joint_topic: str,
) -> pd.DataFrame:
    imu_df = pd.DataFrame(imu_rows).sort_values("timestamp_ns") if imu_rows else pd.DataFrame(columns=[
        "timestamp_ns",
        "imu_linear_acceleration_x",
        "imu_linear_acceleration_y",
        "imu_linear_acceleration_z",
        "imu_angular_velocity_x",
        "imu_angular_velocity_y",
        "imu_angular_velocity_z",
    ])

    joint_df = pd.DataFrame(joint_rows).sort_values("timestamp_ns") if joint_rows else pd.DataFrame(columns=[
        "timestamp_ns",
        "joint_positions",
    ])

    if imu_df.empty and joint_df.empty:
        raise RuntimeError(
            f"No messages found on topics {imu_topic} and {joint_topic}."
        )

    timeline = pd.DataFrame(
        {
            "timestamp_ns": sorted(
                set(imu_df["timestamp_ns"].tolist()) | set(joint_df["timestamp_ns"].tolist())
            )
        }
    )

    tolerance_ns = int(tolerance_ms * 1_000_000)

    merged = pd.merge_asof(
        timeline,
        imu_df,
        on="timestamp_ns",
        direction="nearest",
        tolerance=tolerance_ns,
    )

    merged = pd.merge_asof(
        merged,
        joint_df,
        on="timestamp_ns",
        direction="nearest",
        tolerance=tolerance_ns,
    )

    merged.insert(0, "timestamp", pd.to_datetime(merged["timestamp_ns"], unit="ns", utc=True))
    return merged


def resolve_requested_topics(reader: AnyReader, imu_topic: str, joint_topic: str) -> tuple[str, str]:
    available_topics = {c.topic for c in reader.connections}

    resolved_imu = imu_topic
    resolved_joint = joint_topic

    if resolved_imu not in available_topics and resolved_imu == DEFAULT_IMU_TOPIC and "/imu/data" in available_topics:
        resolved_imu = "/imu/data"

    if (
        resolved_joint not in available_topics
        and resolved_joint == DEFAULT_JOINT_TOPIC
        and "/joint_states" in available_topics
    ):
        resolved_joint = "/joint_states"

    return resolved_imu, resolved_joint


def main() -> None:
    args = parse_args()

    bag_inputs = resolve_bag_inputs(args.bag_path)
    typestore = get_typestore(Stores.ROS2_HUMBLE)

    with AnyReader(bag_inputs, default_typestore=typestore) as reader:
        imu_topic, joint_topic = resolve_requested_topics(
            reader,
            args.imu_topic,
            args.joint_topic,
        )

        wanted_connections = [
            c for c in reader.connections if c.topic in {imu_topic, joint_topic}
        ]

        if not wanted_connections:
            raise RuntimeError(
                f"Neither {args.imu_topic} nor {args.joint_topic} exists in the provided bag."
            )

        if (imu_topic, joint_topic) != (args.imu_topic, args.joint_topic):
            print(
                "Requested topics were not present. "
                f"Using detected topics imu={imu_topic}, joint_states={joint_topic}."
            )

        imu_rows, joint_rows = collect_rows(
            reader,
            wanted_connections,
            imu_topic,
            joint_topic,
        )

    merged_df = align_and_merge(
        imu_rows,
        joint_rows,
        args.tolerance_ms,
        imu_topic,
        joint_topic,
    )
    merged_df.to_csv(args.output, index=False)

    print(f"Wrote {len(merged_df)} rows to {args.output}")


if __name__ == "__main__":
    main()