#!/usr/bin/env python3
"""Passive TurtleBot4 pipeline monitor: capture stamps, receipt ages, and stage gaps.

On laptop (ROS 2 Jazzy environment sourced):
  python3 robot_message_latency_monitor.py --seconds 60 --output /tmp/robot_latency.csv

Optional on Raspberry Pi (with /etc/turtlebot4/setup.bash sourced):
  python3 robot_message_latency_monitor.py --role robot --seconds 60 --output /tmp/pi_latency.csv

READ-ONLY: subscribes to topics; never publishes, sends goals, or changes parameters.
Notes: a header timestamp usually represents capture time, not the exact ROS publish
instant. Cross-device age requires synced clocks. Additional large-image subscribers
can themselves affect DDS traffic, so test at rest and compare against a baseline.
"""

import argparse
import csv
import json
import statistics
import time
from collections import defaultdict, deque
from pathlib import Path


IMAGE_TOPICS = (
    ("rgb_compressed", "/oakd/rgb/image_raw/compressed", "compressed"),
    ("depth_compressed", "/oakd/stereo/image_raw/compressedDepth", "compressed"),
    ("depth_decoded", "/hardware_depth/image_raw", "image"),
)
OTHER_TOPICS = (
    ("yolo_detections", "/semantic/search/detections_json", "json"),
    ("localizer_observation", "/semantic/perception/target_observation_json", "json"),
    ("target_pose", "/semantic/perception/target_pose", "pose"),
    ("localizer_status", "/semantic/perception/status", "status"),
    ("mission_state", "/semantic/mission/state", "status"),
)


def stamp_ns(sec, nanosec):
    return int(sec) * 1_000_000_000 + int(nanosec)


def json_capture_ns(parsed):
    """Extract known detection formats without pretending unknown fields are stamps."""
    if not isinstance(parsed, dict):
        return None
    for parent in (parsed, parsed.get("header", {}), parsed.get("image_header", {})):
        if not isinstance(parent, dict):
            continue
        sec = parent.get("timestamp_sec", parent.get("sec"))
        nsec = parent.get("timestamp_nanosec", parent.get("nanosec"))
        if sec is not None and nsec is not None:
            try:
                return stamp_ns(sec, nsec)
            except (ValueError, TypeError):
                pass
        st = parent.get("stamp")
        if isinstance(st, dict) and "sec" in st and "nanosec" in st:
            try:
                return stamp_ns(st["sec"], st["nanosec"])
            except (ValueError, TypeError):
                pass
    return None


def quantile95(values):
    return sorted(values)[min(len(values) - 1, int(0.95 * len(values)))]


class PipelineMonitor:
    def __init__(self, node, csv_file, duration, role):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage, Image
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String

        self.node = node
        self.csv_file = csv_file
        self.writer = csv.DictWriter(csv_file, fieldnames=[
            "stage", "receipt_utc_epoch_s", "receipt_monotonic_s",
            "header_capture_epoch_s", "capture_age_s", "upstream_gap_s", "detail",
        ])
        self.writer.writeheader()
        self.starts_at = time.monotonic()
        self.last_report = self.starts_at
        self.duration = duration
        self.counts = defaultdict(int)
        self.age_recent = defaultdict(lambda: deque(maxlen=500))
        self.upstream_recent = defaultdict(lambda: deque(maxlen=500))
        self.seen = defaultdict(dict)
        self.subscriptions = []

        entries = IMAGE_TOPICS if role == "robot" else IMAGE_TOPICS + OTHER_TOPICS
        if role == "robot":
            entries = IMAGE_TOPICS[:2]
        types = {"compressed": CompressedImage, "image": Image,
                 "pose": PoseStamped, "json": String, "status": String}
        for stage, topic, kind in entries:
            qos = qos_profile_sensor_data if kind in ("compressed", "image") else 10
            sub = self.node.create_subscription(types[kind], topic,
                lambda msg, s=stage, k=kind: self.on_message(s, k, msg), qos)
            self.subscriptions.append(sub)
        print(f"Subscribed to {len(entries)} topics, role={role}; output={csv_file.name}", flush=True)

    def on_message(self, stage, kind, msg):
        wall_ns = time.time_ns()
        recv_mono = time.monotonic()
        capture_ns = None
        detail = ""
        if kind in ("compressed", "image", "pose"):
            capture_ns = stamp_ns(msg.header.stamp.sec, msg.header.stamp.nanosec)
        elif kind == "json":
            try:
                obj = json.loads(msg.data)
                capture_ns = json_capture_ns(obj)
                if stage == "yolo_detections":
                    detail = f"confirmed={obj.get('confirmed')}; count={len(obj.get('detections', []))}"
                elif stage == "localizer_observation":
                    # The localizer publishes an atomic JSON record with capture stamps
                    # expressed in nanoseconds, not the usual sec/nanosec keys.
                    depth_ns = int(obj.get('depth_timestamp_ns', 0))
                    rgb_ns = int(obj.get('rgb_timestamp_ns', 0))
                    capture_ns = depth_ns if depth_ns > 0 else None
                    if capture_ns is not None and rgb_ns > 0:
                        detail = (f"valid={obj.get('valid')}; reason={obj.get('reason', '')}; "
                                  f"rgb_depth_dt_ms={(depth_ns - rgb_ns) / 1e6:.1f}")
                    else:
                        detail = f"valid={obj.get('valid')}; reason={obj.get('reason', '')}"
                else:
                    detail = "observation event"
            except (json.JSONDecodeError, TypeError):
                detail = "JSON parse failed"
        else:
            detail = msg.data[:170].replace("\n", " ")

        age_s = (wall_ns - capture_ns) / 1e9 if capture_ns and capture_ns > 0 else None
        gap_s = None
        if capture_ns and capture_ns > 0:
            prior_stage = {"depth_decoded": "depth_compressed",
                           "yolo_detections": "rgb_compressed",
                           "localizer_observation": "depth_decoded",
                           "target_pose": "depth_decoded"}.get(stage)
            if prior_stage and capture_ns in self.seen[prior_stage]:
                gap_s = recv_mono - self.seen[prior_stage][capture_ns]
                self.upstream_recent[stage].append(gap_s)
            self.seen[stage][capture_ns] = recv_mono
            # Bounded lookup history; preserves a few minutes of exact stamp matches.
            if len(self.seen[stage]) > 2000:
                for key in list(self.seen[stage])[:500]:
                    del self.seen[stage][key]
        self.counts[stage] += 1
        if age_s is not None:
            self.age_recent[stage].append(age_s)
        self.writer.writerow({
            "stage": stage, "receipt_utc_epoch_s": f"{wall_ns / 1e9:.6f}",
            "receipt_monotonic_s": f"{recv_mono:.6f}",
            "header_capture_epoch_s": f"{capture_ns / 1e9:.6f}" if capture_ns else "",
            "capture_age_s": f"{age_s:.4f}" if age_s is not None else "",
            "upstream_gap_s": f"{gap_s:.4f}" if gap_s is not None else "",
            "detail": detail,
        })
        # Flush each event so an interruption preserves the evidence.
        self.csv_file.flush()

    def report(self):
        elapsed = time.monotonic() - self.starts_at
        print(f"\n[{elapsed:.0f}s] observed receive rates since start:", flush=True)
        for stage in dict.fromkeys((*[t[0] for t in IMAGE_TOPICS], *[t[0] for t in OTHER_TOPICS])):
            if stage not in self.counts:
                continue
            n = self.counts[stage]
            rate = n / max(elapsed, 0.001)
            ages = self.age_recent[stage]
            gaps = self.upstream_recent[stage]
            s = f"  {stage}: {n} msg ({rate:.2f} Hz)"
            if ages:
                s += f" | age median={statistics.median(ages):.3f}s p95={quantile95(ages):.3f}s"
            if gaps:
                s += f" | exact-stamp upstream delay median={statistics.median(gaps):.3f}s (matched {len(gaps)})"
            print(s, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--output", type=Path, default=Path("/tmp/robot_message_latency.csv"))
    parser.add_argument("--role", choices=("laptop", "robot"), default="laptop")
    args = parser.parse_args()
    if args.seconds < 5 or args.seconds > 3600:
        parser.error("--seconds must be 5..3600")

    import rclpy
    from rclpy.node import Node
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node("asn_passive_message_latency_monitor")
    try:
        with args.output.open("w", newline="", encoding="utf-8") as file:
            monitor = PipelineMonitor(node, file, args.seconds, args.role)
            while time.monotonic() - monitor.starts_at < args.seconds:
                rclpy.spin_once(node, timeout_sec=0.2)
                if time.monotonic() - monitor.last_report >= 10:
                    monitor.report()
                    monitor.last_report = time.monotonic()
            monitor.report()
    except KeyboardInterrupt:
        print("\nInterrupted; saved samples.", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(f"Saved: {args.output}", flush=True)


if __name__ == "__main__":
    main()
