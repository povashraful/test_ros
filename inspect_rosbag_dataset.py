
#!/usr/bin/env python3

"""
ROS 2 Bag Dataset Inspector
For ROS 2 Humble

Checks:
1. Recorded topics and message types
2. Message counts and recording duration
3. RGB and depth image properties
4. Rigid-body message structure
5. Number of tracked rigid bodies
6. Timestamp intervals and approximate frequencies

Read-only: does not modify the ROS bag.
"""

import argparse
import os
from collections import defaultdict

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def print_separator():
    print("\n" + "=" * 75)


def get_fields(msg):
    """Get ROS message fields safely."""
    if hasattr(msg, "get_fields_and_field_types"):
        return msg.get_fields_and_field_types()
    return {}


def summarize_value(value, depth=0, max_depth=3):
    """Display message structure without dumping image data."""

    if depth >= max_depth:
        return type(value).__name__

    if isinstance(value, (bytes, bytearray)):
        return f"<binary data: {len(value)} bytes>"

    if isinstance(value, (list, tuple)):
        result = f"Sequence: {len(value)} elements"

        if len(value) > 0:
            result += "\n" + "  " * (depth + 1)
            result += summarize_value(value[0], depth + 1, max_depth)

        return result

    fields = get_fields(value)

    if fields:
        lines = []

        for name in fields:
            item = getattr(value, name)

            if name == "data":
                if hasattr(item, "__len__"):
                    description = f"<data: {len(item)} elements>"
                else:
                    description = "<data>"
            else:
                description = summarize_value(
                    item, depth + 1, max_depth
                )

            lines.append(
                "  " * (depth + 1) + f"{name}: {description}"
            )

        return "\n".join(lines)

    return repr(value)


def inspect_image(msg, topic):
    print(f"\nIMAGE TOPIC: {topic}")

    for field in [
        "height", "width", "encoding",
        "is_bigendian", "step"
    ]:
        if hasattr(msg, field):
            print(f"  {field}: {getattr(msg, field)}")

    if hasattr(msg, "data"):
        print(f"  data size: {len(msg.data)} bytes")


def inspect_rigid_bodies(msg, topic):
    print(f"\nRIGID BODY TOPIC: {topic}")
    print("Message type:", type(msg).__name__)

    fields = get_fields(msg)

    if not fields:
        print("No standard ROS message fields found.")
        return

    for field in fields:
        value = getattr(msg, field)

        print(f"\nField: {field}")

        if isinstance(value, (list, tuple)):
            print("Number of elements:", len(value))

            for index, item in enumerate(value[:5]):
                print(f"\nElement {index}:")
                print(summarize_value(item))

        else:
            print(summarize_value(value))


def main():

    parser = argparse.ArgumentParser(
        description="Inspect a ROS 2 bag dataset"
    )

    parser.add_argument(
        "bag_path",
        help="Path to ROS 2 bag directory"
    )

    parser.add_argument(
        "--storage-id",
        default="sqlite3",
        help="Storage plugin (default: sqlite3)"
    )

    args = parser.parse_args()

    bag_path = os.path.abspath(args.bag_path)

    if not os.path.isdir(bag_path):
        raise SystemExit(
            f"ERROR: Bag directory does not exist: {bag_path}"
        )

    print_separator()
    print("ROS 2 BAG DATASET INSPECTOR")
    print("Bag:", bag_path)

    reader = rosbag2_py.SequentialReader()

    storage_options = rosbag2_py.StorageOptions(
        uri=bag_path,
        storage_id=args.storage_id
    )

    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )

    reader.open(storage_options, converter_options)

    topic_metadata = reader.get_all_topics_and_types()

    topic_types = {
        item.name: item.type
        for item in topic_metadata
    }

    print_separator()
    print("1. RECORDED TOPICS")

    for topic, msg_type in topic_types.items():
        print(f"{topic}")
        print(f"  Type: {msg_type}")

    message_counts = defaultdict(int)
    timestamps = defaultdict(list)
    samples = {}

    print_separator()
    print("2. READING BAG MESSAGES")

    while reader.has_next():

        topic, serialized_data, timestamp = reader.read_next()

        message_counts[topic] += 1
        timestamps[topic].append(timestamp)

        # Keep only a few samples to avoid loading all images.
        if topic not in samples and topic in topic_types:
            msg_class = get_message(topic_types[topic])

            msg = deserialize_message(
                serialized_data,
                msg_class
            )

            samples[topic] = msg

    print_separator()
    print("3. MESSAGE COUNTS AND FREQUENCIES")

    all_timestamps = []

    for topic in topic_types:

        count = message_counts[topic]
        times = timestamps[topic]

        print(f"\nTopic: {topic}")
        print(f"Messages: {count}")

        if not times:
            print("No messages.")
            continue

        start = times[0]
        end = times[-1]
        duration = (end - start) / 1e9

        all_timestamps.extend(times)

        print(f"Duration: {duration:.3f} seconds")
        print(f"Start timestamp: {start}")
        print(f"End timestamp: {end}")

        if duration > 0:
            print(f"Average frequency: {count / duration:.2f} Hz")

        if len(times) > 1:
            intervals = [
                (times[i] - times[i - 1]) / 1e6
                for i in range(1, len(times))
            ]

            average_interval = sum(intervals) / len(intervals)

            print(
                f"Average interval: {average_interval:.2f} ms"
            )

    if all_timestamps:
        total_duration = (
            max(all_timestamps) - min(all_timestamps)
        ) / 1e9

        print_separator()
        print(f"TOTAL RECORDING DURATION: {total_duration:.3f} seconds")

    print_separator()
    print("4. IMAGE INFORMATION")

    for topic, msg in samples.items():

        if topic_types[topic].endswith("/Image"):
            inspect_image(msg, topic)

    print_separator()
    print("5. RIGID BODY INFORMATION")

    rigid_topics = [
        topic for topic, msg_type in topic_types.items()
        if "RigidBodies" in msg_type
        or "RigidBody" in msg_type
    ]

    if not rigid_topics:
        print("No rigid-body message type detected.")
    else:
        for topic in rigid_topics:
            inspect_rigid_bodies(samples[topic], topic)

    print_separator()
    print("6. DATASET SUMMARY")

    for topic, msg_type in topic_types.items():
        print(
            f"{topic:45s} "
            f"{message_counts[topic]:10d} messages "
            f"{msg_type}"
        )

    print_separator()
    print("INSPECTION COMPLETE")
    print("No bag data was modified.")


if __name__ == "__main__":
    main()
