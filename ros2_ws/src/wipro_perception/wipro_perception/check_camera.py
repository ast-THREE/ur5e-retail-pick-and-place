"""Verify the live camera geometry against configured product front faces."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml

from .rgbd import RgbdStream


def check_face(frame, item):
    expected = np.array(item["position"], dtype=float)
    expected[0] -= item["size"][0] / 2
    u, v = frame.camera.project(frame.transform.to_optical(expected))
    column, row = round(u), round(v)
    if not (2 <= column < frame.camera.width - 2 and 2 <= row < frame.camera.height - 2):
        raise ValueError(f"{item['id']} is outside the image")
    xs, ys = np.meshgrid(np.arange(column - 2, column + 3), np.arange(row - 2, row + 3))
    values = frame.depth[ys, xs]
    valid = np.isfinite(values) & (values > 0)
    if np.count_nonzero(valid) < 16:
        raise ValueError(f"Not enough depth samples on {item['id']}")
    points = frame.camera.unproject(xs[valid], ys[valid], values[valid])
    measured = np.median(frame.transform.to_world(points), axis=0)
    return {
        "id": item["id"],
        "pixel_uv": [column, row],
        "depth_m": float(np.median(values[valid])),
        "expected_face_center_m": expected.tolist(),
        "measured_world_point_m": measured.tolist(),
        "position_error_mm": float(1000 * np.linalg.norm(measured - expected)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene-config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    config = yaml.safe_load(args.scene_config.read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node("verify_shelf_camera", parameter_overrides=[Parameter("use_sim_time", value=True)])
    try:
        stream = RgbdStream(node, config["frame_id"])
        frame = stream.wait()
        last_frame = stream.wait(after_ns=frame.stamp.nanoseconds)
        limits = config["camera"]
        if (frame.camera.width, frame.camera.height) != (limits["width"], limits["height"]):
            raise ValueError("Measured camera resolution differs from scene configuration")
        checks = [check_face(frame, item) for item in config["items"]]
        bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
        cv2.imwrite(str(args.output / "camera-rgb.png"), bgr)
        preview = bgr.copy()
        for check in checks:
            u, v = check["pixel_uv"]
            cv2.drawMarker(preview, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 13, 2)
            cv2.putText(
                preview,
                check["id"],
                (u + 7, v - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )
        cv2.imwrite(str(args.output / "camera-check.png"), preview)
        clipped = np.clip(np.nan_to_num(frame.depth, nan=0.0, posinf=0.0, neginf=0.0), 0, 2.5)
        depth_preview = cv2.applyColorMap(np.uint8(clipped * (255 / 2.5)), cv2.COLORMAP_TURBO)
        depth_preview[~np.isfinite(frame.depth) | (frame.depth <= 0)] = 0
        cv2.imwrite(str(args.output / "camera-depth.png"), depth_preview)
        report = {
            "pass": all(check["position_error_mm"] < 8.0 for check in checks),
            "face_center_error_limit_mm": 8.0,
            "camera_info": asdict(frame.camera),
            "optical_frame": frame.frame_id,
            "world_frame": config["frame_id"],
            "frame_interval_sim_s": (last_frame.stamp.nanoseconds - frame.stamp.nanoseconds) / 1e9,
            "depth_encoding": frame.depth_encoding,
            "face_checks": checks,
        }
        (args.output / "camera-check.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
        return 0 if report["pass"] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
