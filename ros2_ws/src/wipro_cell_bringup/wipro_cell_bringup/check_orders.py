"""Verify the ROS order interface against Gazebo physics and MoveIt's scene.

Run against a fresh cell. Only this verifier can move stock to set up test
cases or use Gazebo poses as measurements; execution uses the camera.
"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, String

from wipro_perception.collect import parked_positions, pose_bridge
from .check_cell import first_gazebo_message
from .grasp_scene import CUP_LINK, quat, xyz
from .motion import RobotClient
from .order_node import ORDER_TOPIC, READY_TOPIC, STATUS_TOPIC
from .scene import load_scene
from .suction import Suction

TERMINAL = {"completed", "rejected", "stopped", "failed"}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


class OrderCheck(RobotClient):
    def __init__(self, report):
        super().__init__("verify_retail_orders")
        self.report = report
        self.ready = False
        self.publisher = self.create_publisher(String, ORDER_TOPIC, 10)
        self.create_subscription(String, STATUS_TOPIC, self.on_status, 50)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, READY_TOPIC, self.on_ready, durable)
        self.scene_client = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.gripper = Suction(self)

    def on_ready(self, message):
        self.ready = message.data

    def on_status(self, message):
        event = json.loads(message.data)
        event["received_unix_s"] = time.time()
        self.report["events"].append(event)
        print(json.dumps(event), flush=True)

    def send(self, name, items):
        self.publisher.publish(String(data=json.dumps({"order_id": name, "items": items})))

    def event(self, order_id, predicate, start=0, timeout=30):
        def find():
            return next(
                (
                    event
                    for event in self.report["events"][start:]
                    if event["order_id"] == order_id and predicate(event)
                ),
                None,
            )

        self.wait_until(find, timeout, f"{order_id} status")
        return find()

    def terminal(self, order_id, expected, start=0, timeout=30):
        event = self.event(
            order_id, lambda value: value["event"] in TERMINAL, start=start, timeout=timeout
        )
        require(event["event"] == expected, f"Expected {expected} for {order_id}, received {event}")
        return event

    def reject(self, order_id, items, reason):
        start = len(self.report["events"])
        self.send(order_id, items)
        event = self.terminal(order_id, "rejected", start)
        require(reason in event["reason"], f"Unexpected rejection: {event}")

    def planning_scene(self):
        components = PlanningSceneComponents(
            components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        )
        response = self.service(
            self.scene_client,
            GetPlanningScene.Request(components=components),
            "read verification scene",
            timeout=5,
        )
        world = {item.id: item for item in response.scene.world.collision_objects}
        attached = {
            item.object.id: item for item in response.scene.robot_state.attached_collision_objects
        }
        matrix = response.scene.allowed_collision_matrix
        return world, attached, matrix


def gazebo_poses(config):
    result = subprocess.run(
        [
            "gz",
            "topic",
            "-e",
            "-n",
            "1",
            "--json-output",
            "-t",
            f"/world/{config['world_name']}/pose/info",
        ],
        capture_output=True,
        text=True,
        timeout=8,
        check=True,
    )
    names = {item["id"] for item in config["items"]}
    return {
        pose["name"]: {
            "position_m": [pose["position"].get(axis, 0.0) for axis in "xyz"],
            "quaternion_xyzw": [pose["orientation"].get(axis, 0.0) for axis in "xyzw"],
        }
        for pose in first_gazebo_message(result.stdout)["pose"]
        if pose.get("name") in names
    }


def set_paused(config, paused):
    result = subprocess.run(
        [
            "gz",
            "service",
            "-s",
            f"/world/{config['world_name']}/control",
            "--reqtype",
            "gz.msgs.WorldControl",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "4000",
            "--req",
            f"pause: {str(paused).lower()}",
        ],
        capture_output=True,
        text=True,
        timeout=8,
        check=True,
    )
    require("data: true" in result.stdout, f"Gazebo did not accept pause={paused}: {result.stdout}")


def verify_order(node, config, report, scenario, items):
    node.wait_until(
        lambda: node.ready and node.publisher.get_subscription_count() > 0,
        45,
        "orders ready and subscribed",
    )
    nominal = {item["id"]: item["position"] for item in config["items"]}
    if scenario == "nominal":
        node.reject("unknown-product", ["unlisted"], "unknown products")
        node.reject("duplicate-product", [items[0], items[0]], "appear once")
        accepted, reason = node.gripper.request("attach", items[0])
        require(not accepted and node.gripper.held is None, "Cup accepted a distant object")
        report["distant_seal_rejected"] = {"product": items[0], "reason": reason}
        try:
            set_paused(config, True)
            accepted, reason = node.gripper.request("attach", items[0])
            require(
                not accepted and reason == "simulation_paused", "Cup did not reject a paused attach"
            )
            report["paused_seal_rejected"] = {"product": items[0], "reason": reason}
        finally:
            set_paused(config, False)
        node.gripper.require("status")
        parked = parked_positions(config["items"])
        with pose_bridge(node, config["world_name"]) as mover:
            mover.set({items[-1]: parked[items[-1]]})
            original = gazebo_poses(config)
            node.send("missing-stock", [items[0], items[-1]])
            event = node.terminal("missing-stock", "stopped")
            require(
                event["placed"] == []
                and event["phase"] == "observe"
                and items[-1] in event["reason"],
                f"Missing product was not rejected before motion: {event}",
            )
            require(
                math.dist(
                    original[items[0]]["position_m"], gazebo_poses(config)[items[0]]["position_m"]
                )
                < 0.004,
                "Present stock moved on missing order",
            )
            mover.set({items[-1]: [*nominal[items[-1]][:2], nominal[items[-1]][2] + 0.001]})
    elif scenario == "shifted":
        with pose_bridge(node, config["world_name"]) as mover:
            mover.set({"tea_box": [0.674, 0.16, 0.391]})
    before = gazebo_poses(config)
    if scenario == "shifted":
        require(
            math.dist(before["tea_box"]["position_m"], nominal["tea_box"]) > 0.04,
            "Shifted stock was still at its nominal location",
        )
    report["before"] = before
    report["motion_checks"] = {}
    _, initially_attached, original_matrix = node.planning_scene()
    require(not initially_attached, "Start the verifier with an empty gripper")
    if scenario == "split":
        orders = [("single-item", items[:1]), ("two-items", items[1:])]
    else:
        order_id = "retail-demo" if scenario == "nominal" else "shifted-stock"
        orders = [(order_id, items)]
    report["orders"] = []
    for order_id, batch in orders:
        accepted, completed = verify_batch(node, config, report, original_matrix, order_id, batch)
        report["orders"].append(
            {
                "order_id": order_id,
                "items": batch,
                "accepted_sim_s": accepted["sim_time_s"],
                "completed_sim_s": completed["sim_time_s"],
            }
        )
        if order_id == "single-item":
            node.reject("already-placed", batch, "already placed")
    verify_placements(node, config, report, items)
    first = next(
        event
        for event in report["events"]
        if event["order_id"] == orders[0][0] and event["event"] == "accepted"
    )
    report["duration_sim_s"] = completed["sim_time_s"] - first["sim_time_s"]
    report["duration_wall_s"] = completed["received_unix_s"] - first["received_unix_s"]


def verify_batch(node, config, report, original_matrix, order_id, items):
    node.send(order_id, items)
    accepted = node.event(order_id, lambda event: event["event"] == "accepted")
    node.reject("busy-order", [items[0]], "processing an order")
    for name in items:
        event = node.event(
            order_id,
            lambda value: value["event"] in TERMINAL
            or (value.get("item") == name and value.get("phase") == "retreat"),
            timeout=50,
        )
        require(event["event"] == "phase", f"Order stopped before retreat of {name}: {event}")
        world, attached, matrix = node.planning_scene()
        lifted = gazebo_poses(config)[name]["position_m"]
        before = report["before"][name]["position_m"]
        lift = lifted[2] - before[2]
        observation = node.event(
            order_id, lambda value: value["event"] == "detected" and value.get("item") == name
        )
        detection_error = math.dist(observation["center_m"], before)
        body = attached.get(name)
        require(
            body is not None and body.link_name == CUP_LINK and name not in world,
            f"MoveIt did not model carried {name}",
        )
        size = next(obj["size"] for obj in config["items"] if obj["id"] == name)
        margin = config["task"]["carried_collision_margin_m"]
        padded_size = list(body.object.primitives[0].dimensions)
        require(
            math.dist(padded_size, [length + 2 * margin for length in size]) < 0.001,
            f"MoveIt attached the wrong collision dimensions for {name}",
        )
        report["motion_checks"][name] = {
            "measured_lift_mm": 1e3 * lift,
            "moveit_attachment": body.link_name,
            "moveit_attached_dimensions_m": padded_size,
            "world_body_absent_during_carry": name not in world,
            "support_collision_policy_restored": matrix == original_matrix,
            "vision_center_error_mm": 1e3 * detection_error,
        }
        require(
            matrix == original_matrix,
            f"Support collision allowance still active while carrying {name}",
        )
        require(0.022 <= lift <= 0.055, f"Unexpected measured lift for {name}: {lift:.4f} m")
        require(
            observation["source"] == "/cell/detections" and detection_error < 0.012,
            f"Camera observation outside error limit for {name}: {observation}",
        )
    # The last retreat is followed by transfer, placement, and the final return.
    completed = node.terminal(order_id, "completed", timeout=120)
    require(completed["placed"] == list(items), f"Wrong completion status: {completed}")
    order_events = [event for event in report["events"] if event["order_id"] == order_id]
    return_phases = [
        index
        for index, event in enumerate(order_events)
        if event.get("phase") == "return" and event["event"] == "phase"
    ]
    last_placement = max(
        index for index, event in enumerate(order_events) if event["event"] == "placed"
    )
    require(
        len(return_phases) == 1 and return_phases[0] > last_placement,
        f"Order returned home before all placements finished: {order_id}",
    )
    node.gripper.require("status")
    start = len(report["events"])
    node.send(order_id, items)
    replay = node.terminal(order_id, "rejected", start=start)
    require("already accepted" in replay["reason"], f"Unexpected replay response: {replay}")
    return accepted, completed


def verify_placements(node, config, report, items):
    world, attached, _ = node.planning_scene()
    require(not attached, f"MoveIt still has attached bodies: {attached}")
    after = gazebo_poses(config)
    second = gazebo_poses(config)
    tray = next(obj for obj in config["static_boxes"] if obj["id"] == "tray_base")
    tray_top = tray["position"][2] + tray["size"][2] / 2
    heights = {obj["id"]: obj["size"][2] for obj in config["items"]}
    report["placed"] = {}
    for index, name in enumerate(items):
        slot = config["task"]["tray_slots_xy_m"][index]
        planned = [*slot, tray_top + heights[name] / 2]
        reported = next(
            (
                event["expected_center_m"]
                for event in report["events"]
                if event["event"] == "placed" and event["item"] == name
            ),
            None,
        )
        require(
            reported is not None and math.dist(planned, reported) < 0.001,
            f"Executor reported the wrong tray slot: {name}",
        )
        actual = after[name]["position_m"]
        orientation = after[name]["quaternion_xyzw"]
        drift = math.dist(actual, second[name]["position_m"])
        error = math.dist(actual, planned)
        angle = Rotation.from_quat(orientation).magnitude()
        box = world[name]
        require(
            math.dist(xyz(box.pose), planned) < 0.001
            and Rotation.from_quat(quat(box.pose)).magnitude() < 0.001,
            f"Incorrect MoveIt tray pose: {name}",
        )
        report["placed"][name] = {
            "expected_center_m": planned,
            "measured_center_m": actual,
            "position_error_mm": 1e3 * error,
            "rotation_error_deg": math.degrees(angle),
            "drift_between_samples_mm": 1e3 * drift,
        }
        require(
            error < 0.020
            and abs(actual[2] - planned[2]) < 0.005
            and angle < 0.09
            and drift < 0.002,
            f"{name} did not settle upright in the expected tray slot: {actual}, {orientation}",
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=["nominal", "shifted", "split"], default="nominal")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    config = load_scene(
        Path(get_package_share_directory("wipro_cell_bringup")) / "config/cell.yaml"
    )
    items = tuple(item["id"] for item in config["items"])
    if args.scenario == "shifted":
        items = ("tea_box", "juice_carton", "cereal_box")
    elif args.scenario == "split":
        items = ("juice_carton", "cereal_box", "tea_box")
    report = {
        "checked_at_utc": datetime.now(timezone.utc).isoformat(),
        "scenario": args.scenario,
        "success": False,
        "ordered_items": items,
        "events": [],
    }
    rclpy.init()
    node = OrderCheck(report)
    try:
        verify_order(node, config, report, args.scenario, items)
        report["success"] = True
    except (RuntimeError, TimeoutError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        report["error"] = str(exc)
        node.get_logger().error(str(exc))
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if report["success"] else 1
