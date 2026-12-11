"""Capture varied shelf layouts and generate RGB masks using simulation truth."""

import argparse
from contextlib import contextmanager
from dataclasses import asdict
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile

from geometry_msgs.msg import Pose
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
import yaml

from .geometry import DepthProjector
from .rgbd import RgbdStream


class LayoutMover:
    def __init__(self, node, service_name):
        self.node = node
        self.client = node.create_client(SetEntityPose, service_name)
        if not self.client.wait_for_service(timeout_sec=10):
            raise RuntimeError(f"Could not connect to pose service {service_name}")

    def set(self, positions):
        requests = {}
        for name, position in positions.items():
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, position)
            pose.orientation.w = 1.0
            requests[name] = SetEntityPose.Request(
                entity=Entity(name=name, type=Entity.MODEL), pose=pose
            )
        # DDS discovery can briefly announce a service before its reply channel
        # is matched. Reissuing the same pose is safe for these capture layouts.
        for attempt in range(3):
            futures = {name: self.client.call_async(request) for name, request in requests.items()}
            for name, future in futures.items():
                rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
                if future.done() and future.result().success:
                    del requests[name]
                elif not future.done():
                    self.client.remove_pending_request(future)
            if not requests:
                return
            self.node.get_logger().warning(
                f"Unconfirmed poses on attempt {attempt + 1}: {', '.join(requests)}"
            )
        raise RuntimeError(f"Gazebo pose updates failed: {', '.join(requests)}")

    def restore(self, parked, nominal):
        try:
            self.set(parked)
        finally:
            self.set({name: [x, y, z + 0.001] for name, (x, y, z) in nominal.items()})


@contextmanager
def pose_bridge(node, world):
    """Expose a simulator-only service for the duration of data capture."""
    service_name = f"/world/{world}/set_pose/blocking"
    bridge = subprocess.Popen(
        [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            f"{service_name}@ros_gz_interfaces/srv/SetEntityPose",
        ],
        start_new_session=True,
    )
    try:
        yield LayoutMover(node, service_name)
    finally:
        if bridge.poll() is None:
            os.killpg(bridge.pid, signal.SIGINT)
            try:
                bridge.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(bridge.pid, signal.SIGKILL)
                bridge.wait()


def parked_positions(items):
    return {
        item["id"]: [-1.30, 1.10 + 0.20 * index, item["size"][2] / 2]
        for index, item in enumerate(items)
    }


def fresh_frame(stream, seconds=0.30):
    # Wait in simulation time so this also works when rendering runs slowly.
    last = stream.wait()
    threshold = last.stamp.nanoseconds + int(seconds * 1e9)
    return stream.wait(after_ns=threshold)


def random_layout(rng, items, shelves):
    slots = [(x["position"][2] + x["size"][2] / 2, y) for x in shelves for y in (-0.22, 0.0, 0.22)]
    # Most scenes show a subset of the catalog, so each class can be absent.
    count = int(rng.choice([1, 2, 3], p=[0.20, 0.35, 0.45]))
    selected = rng.choice(len(items), size=count, replace=False)
    layout = {}
    for item_index, slot in zip(selected, rng.choice(len(slots), size=count, replace=False)):
        item = items[item_index]
        support_z, y = slots[slot]
        layout[item["id"]] = [
            float(rng.uniform(0.618, 0.689)),
            float(y + rng.uniform(-0.032, 0.032)),
            float(support_z + item["size"][2] / 2),
        ]
    return layout


def make_mask(world, items, layout):
    mask = np.zeros(world.shape[:2], dtype=np.uint8)
    for label, item in enumerate(items, start=1):
        if item["id"] not in layout:
            continue
        local = world - np.asarray(layout[item["id"]], dtype=np.float32)
        half = np.asarray(item["size"], dtype=np.float32) / 2
        # Use the measured visible surface. The lower bound excludes pixels
        # that hit the support board at the same height as the bottom face.
        inside = np.all(np.abs(local) <= half + 0.002, axis=-1)
        inside &= local[..., 2] > -half[2] + 0.002
        mask[inside] = label
    return mask


def collect(stream, mover, config, output, counts, seed):
    items = config["items"]
    shelves = [
        body for body in config["static_boxes"] if body["id"] in ("shelf_lower", "shelf_upper")
    ]
    parked = parked_positions(items)
    final = {item["id"]: item["position"] for item in items}
    first = stream.wait()
    projector = DepthProjector(first.camera, first.transform)
    capture = Path(tempfile.mkdtemp(prefix="capture-", dir=output))
    manifest = {
        "seed": seed,
        "class_names": [item["id"] for item in items],
        "sizes_m": {item["id"]: item["size"] for item in items},
        "camera": asdict(first.camera),
        "optical_to_world": {
            "rotation": first.transform.rotation.tolist(),
            "translation": first.transform.translation.tolist(),
        },
        "workspace_min": config["camera"]["workspace_min"],
        "workspace_max": config["camera"]["workspace_max"],
        "frames": [],
    }
    try:
        for split_index, (split, count) in enumerate(zip(("train", "validation", "test"), counts)):
            rng = np.random.default_rng(np.random.SeedSequence([seed, split_index]))
            for index in range(count):
                # The fixed empty scene has only one distinct arrangement.
                # Reserve it for the test split and capture it once.
                layout = (
                    {} if split == "test" and index == 0 else random_layout(rng, items, shelves)
                )
                # Park all packages before reusing slots to avoid overlapping
                # dynamic bodies during a swap between layouts.
                mover.set(parked)
                if layout:
                    mover.set({name: [x, y, z + 0.001] for name, (x, y, z) in layout.items()})
                frame = fresh_frame(stream)
                mask = make_mask(projector.world_points(frame.depth), items, layout)
                visible = {
                    name: int(np.count_nonzero(mask == label))
                    for label, name in enumerate(manifest["class_names"], start=1)
                    if name in layout
                }
                if any(pixels < 150 for pixels in visible.values()):
                    raise RuntimeError(
                        f"Insufficient visible surface in {split} layout {index}: {visible}"
                    )
                filename = capture / f"{split}_{index:04d}.npz"
                np.savez_compressed(filename, rgb=frame.rgb, depth=frame.depth, mask=mask)
                manifest["frames"].append(
                    {
                        "file": str(filename.relative_to(output)),
                        "split": split,
                        "positions_m": layout,
                        "visible_pixels": visible,
                    }
                )
                if (index + 1) % 12 == 0 or index + 1 == count:
                    print(f"{split}: {index + 1}/{count} layouts", flush=True)
    finally:
        mover.restore(parked, final)
    published = capture / "manifest.json"
    published.write_text(json.dumps(manifest, indent=2) + "\n")
    published.replace(output / "manifest.json")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene-config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=419)
    parser.add_argument(
        "--counts", type=int, nargs=3, default=[108, 24, 36], metavar=("TRAIN", "VAL", "TEST")
    )
    args = parser.parse_args()
    if min(args.counts) < 1:
        parser.error("Each split needs at least one layout")
    config = yaml.safe_load(args.scene_config.read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node(
        "capture_shelf_dataset", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    try:
        stream = RgbdStream(node, config["frame_id"])
        with pose_bridge(node, config["world_name"]) as mover:
            collect(stream, mover, config, args.output, args.counts, args.seed)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
