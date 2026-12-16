#!/usr/bin/env python3
"""Inspect rosbag2 metadata without decoding or modifying the bag."""
import argparse
import json
from pathlib import Path

import yaml


def inspect(bag: Path):
    meta_path = bag / "metadata.yaml" if bag.is_dir() else bag
    data = yaml.safe_load(meta_path.read_text())
    info = data.get("rosbag2_bagfile_information", data)
    topics = []
    for entry in info.get("topics_with_message_count", []):
        md = entry.get("topic_metadata", {})
        topics.append({
            "topic": md.get("name"),
            "type": md.get("type"),
            "messages": entry.get("message_count"),
            "serialization_format": md.get("serialization_format"),
        })
    return {
        "bag": str(bag),
        "duration_ns": info.get("duration", {}).get("nanoseconds"),
        "message_count": info.get("message_count"),
        "storage_identifier": info.get("storage_identifier"),
        "topics": topics,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    result = inspect(args.bag)
    text = json.dumps(result, indent=2, ensure_ascii=False)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
