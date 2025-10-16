#!/usr/bin/env python3
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import pandas as pd
import re
import os
import sys

def bag_to_dataframe(bag_path: str, topic_regex: str = r"^/metrics/.*$") -> pd.DataFrame:
    # Open reader
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap")
    converter_options = rosbag2_py.ConverterOptions("", "")
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    # Collect topic type info
    topics = reader.get_all_topics_and_types()
    topic_type_map = {t.name: t.type for t in topics}

    # Filter topics by regex
    metrics_topics = [t for t in topic_type_map if re.match(topic_regex, t)]
    if not metrics_topics:
        print("No topics matched the regex:", topic_regex)
        return pd.DataFrame()

    print(f"Found metrics topics: {metrics_topics}")

    # Preload message types
    msg_types = {t: get_message(topic_type_map[t]) for t in metrics_topics}

    rows = []
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic not in metrics_topics:
            continue

        msg = deserialize_message(data, msg_types[topic])
        row = {"timestamp": t * 1e-9, "topic": topic}  # ns → s

        # Use __slots__ to get fields of the ROS2 message
        for field in msg.__slots__:
            value = getattr(msg, field)
            row[f"{topic}.{field}"] = value


        rows.append(row)

    return pd.DataFrame(rows)

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <bag_path>")
        sys.exit(1)

    bag_path = sys.argv[1]
    df = bag_to_dataframe(bag_path)

    if df.empty:
        print("No data extracted.")
        sys.exit(0)

    print("\n=== First few rows ===")
    print(df.head())

    out_file = os.path.join(bag_path, "metrics.csv")
    df.to_csv(out_file, index=False)
    print(f"\nSaved all metrics to {out_file}")

