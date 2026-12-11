"""Execute a commissioning approach using a recent live product detection."""

import argparse
import json
import math
from pathlib import Path

import rclpy
from rclpy.time import Time
from vision_msgs.msg import Detection3DArray

from wipro_perception.node import DETECTIONS_TOPIC
from .check_cell import scene_objects, validate_trajectory
from .motion import RobotClient


def acquire(node, item):
    latest = None

    def on_detections(message):
        nonlocal latest
        latest = message

    def observable():
        if latest is None or latest.header.frame_id != "world":
            return False
        age_ns = node.get_clock().now().nanoseconds - Time.from_msg(latest.header.stamp).nanoseconds
        return -100_000_000 <= age_ns < 800_000_000 and any(d.id == item for d in latest.detections)

    subscription = node.create_subscription(Detection3DArray, DETECTIONS_TOPIC, on_detections, 5)
    try:
        node.wait_until(observable, 12, f"a recent world-frame detection of {item}")
        return next(d for d in latest.detections if d.id == item)
    finally:
        node.destroy_subscription(subscription)


def execute_approach(node, item, report):
    start = node.measured()
    detection = acquire(node, item)
    center = detection.bbox.center.position
    center_xyz = [center.x, center.y, center.z]
    shape = scene_objects(node).get(item)
    if shape is None:
        raise RuntimeError(f"The commissioning collision scene is missing {item}")
    primitive = shape.primitive_poses[0].position
    origin = shape.pose.position
    collision_center = [origin.x + primitive.x, origin.y + primitive.y, origin.z + primitive.z]
    if math.dist(collision_center, center_xyz) > 0.025:
        raise RuntimeError(
            f"The planning scene for {item} is stale. Restart the cell before this check."
        )

    front = [center.x - detection.bbox.size.x / 2, center.y, center.z]
    standoff_m = 0.17
    approach = [front[0] - standoff_m, front[1], front[2]]
    orientation = [0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5)]
    report.update(
        {
            "source_topic": DETECTIONS_TOPIC,
            "source_stamp_ns": Time.from_msg(detection.header.stamp).nanoseconds,
            "product_center_m": center_xyz,
            "measured_face_center_m": front,
            "requested_approach_m": approach,
            "standoff_m": standoff_m,
        }
    )
    joints = node.ik(approach, orientation)
    plan = node.plan(joints, "vision_approach")
    report["approach_collision_samples"] = validate_trajectory(node, plan.trajectory)
    report["approach_motion"] = node.execute(plan, joints, "vision_approach")
    reached = node.fk().position
    report["reached_approach_m"] = [reached.x, reached.y, reached.z]
    report["approach_error_mm"] = 1e3 * math.dist(report["reached_approach_m"], approach)
    returning = node.plan(start, "return_to_start")
    report["return_collision_samples"] = validate_trajectory(node, returning.trajectory)
    report["return_motion"] = node.execute(returning, start, "return_to_start")
    if report["approach_error_mm"] >= 15.0:
        raise RuntimeError("Reached tool position exceeded the approach error tolerance")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--item", default="cereal_box")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = {"pass": False, "item": args.item}
    rclpy.init()
    node = RobotClient("verify_vision_approach")
    try:
        execute_approach(node, args.item, report)
        report["pass"] = True
    except (RuntimeError, TimeoutError, ValueError) as exc:
        report["error"] = str(exc)
        node.get_logger().error(str(exc))
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if report["pass"] else 1
