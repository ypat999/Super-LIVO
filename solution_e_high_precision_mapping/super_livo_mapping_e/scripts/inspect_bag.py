#!/usr/bin/env python3
"""Inspect rosbag2 metadata and optionally audit timestamp/QoS continuity.

The original metadata-only mode remains available. Timestamp diagnostics never
rewrite the bag: raw arrival order is checked for header reversals, while gap
statistics use sorted header times. Empty recorded offered-QoS metadata is
reported as unknown, not as a compatible QoS profile.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import yaml


QOS_RELIABILITY = {
    0: "system_default", 1: "reliable", 2: "best_effort", 3: "unknown",
    "system_default": "system_default", "reliable": "reliable",
    "best_effort": "best_effort", "best-effort": "best_effort",
}
QOS_DURABILITY = {
    0: "system_default", 1: "transient_local", 2: "volatile", 3: "unknown",
    "transient_local": "transient_local", "volatile": "volatile",
}
QOS_HISTORY = {
    0: "system_default", 1: "keep_last", 2: "keep_all", 3: "unknown",
    "keep_last": "keep_last", "keep_all": "keep_all",
}


def _qos_value(mapping: dict[Any, str], value: Any) -> str:
    if value is None:
        return "unknown"
    return mapping.get(value, mapping.get(str(value), f"unrecognized:{value}"))


def parse_offered_qos(raw: Any) -> list[dict[str, Any]]:
    if raw is None or raw == "":
        return []
    if isinstance(raw, str):
        parsed = yaml.safe_load(raw)
    else:
        parsed = raw
    if parsed is None:
        return []
    if isinstance(parsed, dict):
        parsed = [parsed]
    if not isinstance(parsed, list):
        return [{"parse_error": "offered QoS is not a YAML list/mapping"}]
    profiles = []
    for item in parsed:
        if not isinstance(item, dict):
            profiles.append({"parse_error": "offered QoS entry is not a mapping"})
            continue
        profiles.append({
            "reliability": _qos_value(QOS_RELIABILITY, item.get("reliability")),
            "durability": _qos_value(QOS_DURABILITY, item.get("durability")),
            "history": _qos_value(QOS_HISTORY, item.get("history")),
            "depth": item.get("depth"),
        })
    return profiles


def inspect(bag: Path) -> dict[str, Any]:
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
            "offered_qos": parse_offered_qos(md.get("offered_qos_profiles")),
            "offered_qos_raw_empty": md.get("offered_qos_profiles", "") == "",
        })
    return {
        "bag": str(bag),
        "metadata_path": str(meta_path),
        "duration_ns": info.get("duration", {}).get("nanoseconds"),
        "message_count": info.get("message_count"),
        "storage_identifier": info.get("storage_identifier"),
        "topics": topics,
    }


def load_requested_qos(path: Path | None) -> dict[str, dict[str, Any]]:
    if path is None:
        return {}
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError("requested QoS file must be a topic mapping")
    result = {}
    for topic, profile in data.items():
        if not isinstance(profile, dict):
            raise ValueError(f"requested QoS for {topic} must be a mapping")
        result[topic] = {
            "reliability": _qos_value(QOS_RELIABILITY, profile.get("reliability")),
            "durability": _qos_value(QOS_DURABILITY, profile.get("durability")),
            "history": _qos_value(QOS_HISTORY, profile.get("history")),
            "depth": profile.get("depth"),
        }
    return result


def qos_compatibility(offered: list[dict[str, Any]],
                      requested: dict[str, Any] | None) -> dict[str, Any]:
    if requested is None:
        return {"status": "not_checked", "reason": "no requested profile supplied"}
    requested_reliability = requested.get("reliability", "unknown")
    requested_durability = requested.get("durability", "unknown")
    if requested_reliability in ("unknown", "system_default") or \
            requested_durability in ("unknown", "system_default"):
        return {"status": "unknown", "reason": "requested reliability/durability is unspecified",
                "requested": requested}
    if not offered:
        return {"status": "unknown", "reason": "recorded offered QoS is empty",
                "requested": requested}
    incompatible = []
    for profile in offered:
        reasons = []
        off_rel, req_rel = profile.get("reliability"), requested.get("reliability")
        if off_rel == "best_effort" and req_rel == "reliable":
            reasons.append("offered best_effort cannot satisfy requested reliable")
        off_dur, req_dur = profile.get("durability"), requested.get("durability")
        if off_dur == "volatile" and req_dur == "transient_local":
            reasons.append("offered volatile cannot satisfy requested transient_local")
        if not reasons:
            return {"status": "compatible", "matched_offered_profile": profile,
                    "requested": requested,
                    "scope": "recorded offered vs playback override, not live subscriber discovery"}
        incompatible.extend(reasons)
    return {"status": "incompatible", "reasons": sorted(set(incompatible)),
            "requested": requested, "offered": offered}


def _dt_stats(times: list[float], threshold: float | None) -> dict[str, Any]:
    if len(times) < 2:
        return {"count": len(times), "dt_count": 0}
    ordered = sorted(times)
    gaps = [b-a for a, b in zip(ordered, ordered[1:])]
    positive = [g for g in gaps if g > 0]
    if not positive:
        return {"count": len(times), "dt_count": len(gaps), "all_zero_or_negative": True}
    values = sorted(positive)

    def percentile(p: float) -> float:
        pos = (len(values)-1)*p
        lo = int(math.floor(pos)); hi = int(math.ceil(pos))
        return values[lo] + (values[hi]-values[lo])*(pos-lo)

    over = []
    if threshold is not None:
        over = [{"index": i+1, "previous_s": ordered[i], "current_s": ordered[i+1],
                 "gap_s": gap}
                for i, gap in enumerate(gaps) if gap > threshold]
    return {
        "count": len(times), "dt_count": len(gaps),
        "median_s": percentile(0.5), "p95_s": percentile(0.95),
        "p99_s": percentile(0.99), "max_s": max(gaps),
        "threshold_s": threshold, "over_threshold_count": len(over),
        "over_threshold_first_20": over[:20],
    }


def audit_bag(bag: Path, topics: list[str], required_topics: list[str],
              requested_qos_path: Path | None,
              gap_thresholds: dict[str, float]) -> dict[str, Any]:
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    result = inspect(bag)
    requested = load_requested_qos(requested_qos_path)
    known = {entry["topic"]: entry for entry in result["topics"]}
    selected = set(topics) | set(required_topics) | set(gap_thresholds)
    errors, warnings = [], []
    for topic in sorted(set(required_topics)):
        if topic not in known:
            errors.append(f"required topic missing: {topic}")
    for topic in sorted(selected):
        if topic not in known:
            errors.append(f"inspected topic missing from metadata: {topic}")
    for topic, threshold in gap_thresholds.items():
        if threshold <= 0 or not math.isfinite(threshold):
            errors.append(f"invalid gap threshold for {topic}: {threshold}")

    states: dict[str, dict[str, Any]] = {}
    decode_error = None
    if selected:
        try:
            store = get_typestore(Stores.ROS2_HUMBLE)
            with Reader(bag) as reader:
                connections = [c for c in reader.connections if c.topic in selected]
                for conn, bag_ns, raw in reader.messages(connections=connections):
                    state = states.setdefault(conn.topic, {
                        "header_times": [], "bag_times": [], "missing_header": 0,
                        "deserialize_errors": 0, "raw_header_reversals": 0,
                        "raw_bag_time_reversals": 0, "zero_header_stamps": 0,
                        "_last_header": None, "_last_bag_ns": None,
                    })
                    state["bag_times"].append(bag_ns*1e-9)
                    if state["_last_bag_ns"] is not None and bag_ns < state["_last_bag_ns"]:
                        state["raw_bag_time_reversals"] += 1
                    state["_last_bag_ns"] = bag_ns
                    try:
                        msg = store.deserialize_cdr(raw, conn.msgtype)
                        stamp = msg.header.stamp
                        header_s = stamp.sec + stamp.nanosec*1e-9
                    except Exception:
                        state["deserialize_errors"] += 1
                        continue
                    if not math.isfinite(header_s) or header_s <= 0:
                        state["zero_header_stamps"] += 1
                    if state["_last_header"] is not None and header_s < state["_last_header"]:
                        state["raw_header_reversals"] += 1
                    state["_last_header"] = header_s
                    state["header_times"].append(header_s)
        except Exception as exc:
            decode_error = f"{type(exc).__name__}: {exc}"
            errors.append(f"bag decode failed: {decode_error}")

    topic_reports = {}
    for topic in sorted(selected):
        meta = known.get(topic, {})
        state = states.get(topic, {})
        header_times = state.get("header_times", [])
        bag_times = state.get("bag_times", [])
        header_stats = _dt_stats(header_times, gap_thresholds.get(topic))
        bag_stats = _dt_stats(bag_times, gap_thresholds.get(topic))
        if header_stats.get("over_threshold_count"):
            errors.append(f"{topic}: {header_stats['over_threshold_count']} header gaps over threshold")
        if bag_stats.get("over_threshold_count"):
            errors.append(f"{topic}: {bag_stats['over_threshold_count']} bag-arrival gaps over threshold")
        if state.get("deserialize_errors"):
            errors.append(f"{topic}: {state['deserialize_errors']} message decode errors")
        if state.get("raw_header_reversals"):
            warnings.append(f"{topic}: {state['raw_header_reversals']} raw header-stamp reversals")
        if state.get("raw_bag_time_reversals"):
            warnings.append(f"{topic}: {state['raw_bag_time_reversals']} raw bag-time reversals")
        if state.get("zero_header_stamps"):
            warnings.append(f"{topic}: {state['zero_header_stamps']} zero/invalid header stamps")
        expected = meta.get("messages")
        if expected is not None and len(bag_times) != expected:
            errors.append(f"{topic}: decoded {len(bag_times)} messages, metadata says {expected}")
        qos = qos_compatibility(meta.get("offered_qos", []), requested.get(topic))
        if qos["status"] == "incompatible":
            errors.append(f"{topic}: QoS incompatible: {qos['reasons']}")
        elif qos["status"] == "unknown":
            warnings.append(f"{topic}: offered QoS unknown")
        topic_reports[topic] = {
            "type": meta.get("type"), "metadata_message_count": expected,
            "decoded_message_count": len(bag_times),
            "header_time": header_stats, "bag_arrival_time": bag_stats,
            "raw_header_reversals": state.get("raw_header_reversals", 0),
            "raw_bag_time_reversals": state.get("raw_bag_time_reversals", 0),
            "zero_or_invalid_header_stamps": state.get("zero_header_stamps", 0),
            "deserialize_errors": state.get("deserialize_errors", 0),
            "evaluation_order": "downstream metrics must sort valid estimates by header stamp; bag bytes are not rewritten",
            "qos": qos,
        }
    result.update({
        "audit_version": "e_bag_continuity_qos.v1",
        "decode_error": decode_error,
        "topics_audited": sorted(selected),
        "topic_reports": topic_reports,
        "requested_qos_source": str(requested_qos_path) if requested_qos_path else None,
        "gap_thresholds_s": gap_thresholds,
        "errors": errors, "warnings": warnings,
        "ok": not errors,
        "strict_warnings_pass": not errors and not warnings,
        "limitations": [
            "QoS compatibility compares recorded offered profiles with optional playback overrides, not live subscriptions.",
            "A gap threshold is enforced only for explicitly configured topics.",
            "Metadata-only mode does not decode messages or establish header continuity.",
        ],
    })
    return result


def parse_topic_threshold(values: list[str]) -> dict[str, float]:
    result = {}
    for value in values:
        if "=" not in value:
            raise argparse.ArgumentTypeError("--max-gap-s must be TOPIC=SECONDS")
        topic, raw = value.rsplit("=", 1)
        if not topic:
            raise argparse.ArgumentTypeError("empty topic in --max-gap-s")
        result[topic] = float(raw)
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--topic", action="append", default=[],
                        help="topic to decode/audit; repeatable")
    parser.add_argument("--require-topic", action="append", default=[],
                        help="topic that must exist and be decoded; repeatable")
    parser.add_argument("--requested-qos", type=Path,
                        help="playback/subscription QoS YAML or JSON topic mapping")
    parser.add_argument("--max-gap-s", action="append", default=[], metavar="TOPIC=SECONDS",
                        help="maximum sorted header/arrival gap enforced for a topic")
    parser.add_argument("--fail-on-warning", action="store_true",
                        help="also fail for reversals, unknown QoS or other warnings")
    args = parser.parse_args()
    thresholds = parse_topic_threshold(args.max_gap_s)
    if args.topic or args.require_topic or thresholds or args.requested_qos:
        result = audit_bag(args.bag, args.topic, args.require_topic,
                           args.requested_qos, thresholds)
        failed = not result["ok"] or (args.fail_on_warning and not result["strict_warnings_pass"])
    else:
        result = inspect(args.bag)
        failed = False
    text = json.dumps(result, indent=2, ensure_ascii=False)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text + "\n")
    print(text)
    if failed:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
