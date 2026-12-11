"""Verify live ROS detections with changed positions and a missing product."""

import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray
import yaml

from .collect import parked_positions, pose_bridge
from .node import DETECTIONS_TOPIC, OVERLAY_TOPIC
from .rgbd import rgb_array


class Observer(Node):
    def __init__(self):
        super().__init__(
            "verify_live_perception", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.detections = None
        self.overlay = None
        self.create_subscription(Detection3DArray, DETECTIONS_TOPIC, self.on_detections, 5)
        self.create_subscription(Image, OVERLAY_TOPIC, self.on_overlay, qos_profile_sensor_data)

    def on_detections(self, message):
        self.detections = message

    def on_overlay(self, message):
        self.overlay = message

    def wait(self, after_ns=0, timeout=15):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.detections and self.overlay:
                stamp = Time.from_msg(self.detections.header.stamp)
                if (
                    stamp.nanoseconds > after_ns
                    and self.detections.header.stamp == self.overlay.header.stamp
                ):
                    return self.detections, self.overlay
            rclpy.spin_once(self, timeout_sec=0.1)
        raise TimeoutError("No synchronized live detection and overlay")


def check(observer, name, expected, frame_id, output, after_ns=0):
    message, image = observer.wait(after_ns=after_ns)
    if message.header.frame_id != frame_id:
        raise ValueError(f"Wrong detection frame: {message.header.frame_id}")
    measured = {}
    for detection in message.detections:
        position = detection.bbox.center.position
        measured[detection.id] = {
            "center_m": [position.x, position.y, position.z],
            "score": detection.results[0].hypothesis.score,
        }
    for product, result in measured.items():
        if product in expected:
            error = np.linalg.norm(np.asarray(result["center_m"]) - expected[product])
            result["error_mm"] = float(1e3 * error)
    passed = measured.keys() == expected.keys() and all(
        result["error_mm"] < 15.0 for result in measured.values()
    )
    cv2.imwrite(str(output / f"live-{name}.png"), cv2.cvtColor(rgb_array(image), cv2.COLOR_RGB2BGR))
    return {"name": name, "pass": passed, "expected_centers_m": expected, "detections": measured}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene-config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    config = yaml.safe_load(args.scene_config.read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    nominal = {item["id"]: item["position"] for item in config["items"]}
    parked = parked_positions(config["items"])
    rearranged = {
        "cereal_box": [0.676, 0.18, 0.77],
        "tea_box": [0.627, -0.20, 0.39],
        "juice_carton": [0.663, 0.05, 0.41],
    }
    rclpy.init()
    observer = Observer()
    checks = []
    report = {
        "pass": False,
        "center_error_limit_mm": 15.0,
        "world_frame": config["frame_id"],
        "checks": checks,
    }
    try:
        checks.append(check(observer, "nominal", nominal, config["frame_id"], args.output))
        with pose_bridge(observer, config["world_name"]) as mover:
            try:
                mover.set(parked)
                mover.set(rearranged)
                stamp = observer.get_clock().now().nanoseconds + 400_000_000
                checks.append(
                    check(
                        observer, "rearranged", rearranged, config["frame_id"], args.output, stamp
                    )
                )
                mover.set({"juice_carton": parked["juice_carton"]})
                missing = {
                    name: point for name, point in rearranged.items() if name != "juice_carton"
                }
                stamp = observer.get_clock().now().nanoseconds + 400_000_000
                checks.append(
                    check(
                        observer, "missing-juice", missing, config["frame_id"], args.output, stamp
                    )
                )
            finally:
                mover.restore(parked, nominal)
        report["pass"] = all(result["pass"] for result in checks)
    except (RuntimeError, TimeoutError, ValueError) as exc:
        report["error"] = str(exc)
        observer.get_logger().error(str(exc))
    finally:
        (args.output / "live-check.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
        observer.destroy_node()
        rclpy.try_shutdown()
    return 0 if report["pass"] else 1
