"""Execute one camera-guided shelf order at a time."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import MoveItErrorCodes
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection3DArray
import yaml

from wipro_perception.detector import MIN_VOTE
from wipro_perception.node import DETECTIONS_TOPIC
from .grasp_scene import GraspScene, allow_contact, pose_at, quat, relative_pose, xyz
from .motion import JOINTS, RobotClient
from .scene import load_scene
from .suction import Suction

ORDER_TOPIC = "/order"
STATUS_TOPIC = "/order_status"
READY_TOPIC = "/cell/orders_ready"
# A +90 degree rotation about world Y sends the cup axis (+tool Z) along +world X.
SHELF_TOOL_QUAT = (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))
MAX_DETECTION_AGE_NS = 900_000_000


@dataclass(frozen=True)
class Order:
    order_id: str
    items: tuple[str, ...]


class ProductUnavailable(Exception):
    """A requested product was absent from a fresh shelf observation."""


def load_task(config):
    """Check the task settings before accepting any orders."""
    task = config["task"]
    for fixture in ("shelf_lower", "shelf_upper", "tray_base"):
        if not any(body["id"] == fixture for body in config["static_boxes"]):
            raise ValueError(f"Order task requires fixture {fixture}")
    for key in ("observe_joints_rad", "shelf_ik_seed_rad", "tray_ik_seed_rad"):
        values = task.get(key)
        if (
            not isinstance(values, list)
            or len(values) != len(JOINTS)
            or not all(isinstance(value, (int, float)) and math.isfinite(value) for value in values)
        ):
            raise ValueError(f"Expected six finite joint angles in task.{key}")
    slots = task.get("tray_slots_xy_m")
    if not isinstance(slots, list) or not slots:
        raise ValueError("Expected finite XY pairs in task.tray_slots_xy_m")
    for slot in slots:
        if not isinstance(slot, list) or len(slot) != 2:
            raise ValueError("Expected finite XY pairs in task.tray_slots_xy_m")
        if not all(isinstance(value, (int, float)) and math.isfinite(value) for value in slot):
            raise ValueError("Expected finite XY pairs in task.tray_slots_xy_m")
    for key in (
        "pregrasp_gap_m",
        "seal_gap_m",
        "lift_m",
        "upper_shelf_lift_backoff_m",
        "carried_collision_margin_m",
        "shelf_clearance_m",
        "preplace_height_m",
        "release_height_m",
        "joint_motion_scaling",
        "return_motion_scaling",
    ):
        value = task.get(key)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Expected a finite positive value in task.{key}")
        if key.endswith("_scaling") and value > 1.0:
            raise ValueError(f"Expected task.{key} no greater than 1.0")
    if task["carried_collision_margin_m"] >= min(task["lift_m"], task["release_height_m"]):
        raise ValueError(
            "The carried collision margin must fit within the lift and release clearances"
        )
    return task


def parse_order(payload):
    """Validate the JSON fields. Product availability is checked by the node."""
    if not isinstance(payload, dict):
        raise ValueError("expected a JSON object")
    order_id = payload.get("order_id", uuid4().hex[:12])
    if not isinstance(order_id, str) or not re.fullmatch(r"[\w.-]{1,64}", order_id, re.ASCII):
        raise ValueError("order_id must contain 1–64 letters, digits, dots, dashes, or underscores")
    items = payload.get("items")
    if not isinstance(items, list) or not items or any(not isinstance(item, str) for item in items):
        raise ValueError("items must be a non-empty list of product IDs")
    if len(set(items)) != len(items):
        raise ValueError("each product may appear once per order")
    return Order(order_id, tuple(items))


class OrderNode(RobotClient):
    """Run one order at a time and publish progress on /order_status.

    Callbacks collect input. serve() starts the sequence after the order callback
    returns, so the service/action waits can continue processing ROS messages.
    """

    def __init__(self):
        super().__init__("retail_order_executor")
        share = Path(get_package_share_directory("wipro_cell_bringup"))
        self.declare_parameter("scene_config", str(share / "config/cell.yaml"))
        config = load_scene(self.get_parameter("scene_config").value)
        self.task = load_task(config)
        suction_path = Path(get_package_share_directory("wipro_suction")) / "config/suction.yaml"
        self.tip = yaml.safe_load(suction_path.read_text())["tip_offset_m"]
        self.scene = GraspScene(self, config["items"], self.task["carried_collision_margin_m"])
        self.suction = Suction(self)
        self.fixtures = {body["id"]: body for body in config["static_boxes"]}
        self.home = dict(zip(JOINTS, self.task["observe_joints_rad"]))
        self.slots = self.task["tray_slots_xy_m"]
        self.placed = {}
        self.accepted_ids = set()
        # The callback sets pending; the main loop moves it to active.
        self.pending = None
        self.active = None
        self.latest = None
        self.scene_ready = False
        self.ready = False
        self.faulted = False
        self.stage = "idle"
        self.current_item = None
        self.completed_items = []
        self.status_pub = self.create_publisher(String, STATUS_TOPIC, 30)
        self.create_subscription(String, ORDER_TOPIC, self.on_order, 10)
        self.create_subscription(Detection3DArray, DETECTIONS_TOPIC, self.on_detections, 5)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/cell/scene_ready", self.on_ready, durable)
        self.ready_pub = self.create_publisher(Bool, READY_TOPIC, durable)
        self.ready_pub.publish(Bool(data=False))

    def on_detections(self, message):
        self.latest = message

    def on_ready(self, message):
        self.scene_ready = message.data

    def publish(self, event, order_id=None, **detail):
        status = {
            "event": event,
            "order_id": order_id,
            "sim_time_s": self.get_clock().now().nanoseconds / 1e9,
        }
        status.update(detail)
        self.status_pub.publish(String(data=json.dumps(status, separators=(",", ":"))))
        self.get_logger().info(json.dumps(status))

    def on_order(self, message):
        order_id = None
        try:
            # Preserve the caller's ID in validation errors when it is usable.
            envelope = json.loads(message.data)
            if isinstance(envelope, dict) and isinstance(envelope.get("order_id"), str):
                order_id = envelope["order_id"][:64]
            order = parse_order(envelope)
            order_id = order.order_id
            unknown = set(order.items) - self.scene.items.keys()
            already_placed = set(order.items) & self.placed.keys()
            if unknown:
                raise ValueError(f"unknown products: {', '.join(sorted(unknown))}")
            if order_id in self.accepted_ids:
                raise ValueError("order_id already accepted")
            if already_placed:
                raise ValueError(f"already placed: {', '.join(sorted(already_placed))}")
            if len(order.items) + len(self.placed) > len(self.slots):
                raise ValueError("insufficient tray slots")
            if self.faulted:
                raise ValueError("cell in fault state; restart to reset")
            if not self.ready or not self.scene_ready:
                raise ValueError("cell is starting")
            if self.active is not None or self.pending is not None:
                raise ValueError("cell is processing an order")
            self.pending = order
            self.accepted_ids.add(order_id)
            self.publish("accepted", order_id, items=order.items)
        except (ValueError, TypeError) as exc:
            self.publish("rejected", order_id, reason=str(exc))

    def phase(self, stage, **info):
        self.stage = stage
        self.publish("phase", self.active.order_id, phase=stage, item=self.current_item, **info)

    def fresh_frame(self, after=0):
        frame = self.latest
        if frame is None or frame.header.frame_id != "world":
            return None
        stamp = Time.from_msg(frame.header.stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp
        if stamp < after or not -100_000_000 <= age <= MAX_DETECTION_AGE_NS:
            return None
        return frame

    def observe(self, wanted, timeout=5.0):
        """Wait for requested stock in a new, recent world-frame camera message."""
        after = self.get_clock().now().nanoseconds
        poses = {}

        def has_products():
            frame = self.fresh_frame(after)
            if frame is None:
                return False
            poses.clear()
            for detection in frame.detections:
                name = detection.id
                if name not in self.scene.items or name in self.placed:
                    continue
                if not detection.results:
                    continue
                confidence = detection.results[0].hypothesis.score
                if not (confidence >= MIN_VOTE):
                    continue
                position = xyz(detection.bbox.center)
                if all(math.isfinite(value) for value in position):
                    poses[name] = pose_at(position)
            return set(wanted) <= poses.keys()

        try:
            self.wait_until(has_products, timeout, "fresh product detections")
        except TimeoutError as exc:
            if self.fresh_frame(after) is None:
                raise TimeoutError(f"No fresh world-frame messages on {DETECTIONS_TOPIC}") from exc
            missing = sorted(set(wanted) - poses.keys())
            raise ProductUnavailable(f"products absent or occluded: {', '.join(missing)}") from exc
        return poses

    def top(self, fixture):
        """Return the upper surface height of an axis-aligned fixture."""
        obj = self.fixtures[fixture]
        return obj["position"][2] + obj["size"][2] / 2

    def support(self, pose, size):
        """Match the observed carton bottom to a shelf's support surface."""
        bottom = pose.position.z - size[2] / 2
        board = min(("shelf_lower", "shelf_upper"), key=lambda name: abs(bottom - self.top(name)))
        if abs(bottom - self.top(board)) > 0.025:
            raise RuntimeError("Detected carton does not rest near a known shelf board")
        return board

    def go_home(self):
        current = self.measured()
        if max(abs(current[joint] - self.home[joint]) for joint in JOINTS) > 0.025:
            self.move_joints(self.home, "observe_pose", self.task["return_motion_scaling"])

    def move_joints(self, joints, stage, scaling):
        # OMPL is stochastic. Retry rejected plans before committing motion.
        for attempt in range(3):
            plan = self.plan(joints, stage, allowed_time=5.0, scaling=scaling)
            if plan.error_code.val == MoveItErrorCodes.SUCCESS:
                self.execute(plan, joints, stage)
                return
            self.get_logger().warning(
                f"{stage} plan {attempt + 1}/3 rejected: {plan.error_code.val}"
            )
        raise RuntimeError(f"No valid joint plan for {stage}: {plan.error_code.val}")

    def move(self, position, orientation, stage, straight=False, seed=None):
        self.phase(stage, tool_goal_m=list(map(float, position)))
        if straight:
            plan, joints = self.cartesian(position, orientation, stage)
            self.execute(plan, joints, stage)
        else:
            joints = self.ik(position, orientation, seed=seed)
            self.move_joints(joints, stage, self.task["joint_motion_scaling"])
        reached = self.fk()
        orientation_error = (
            Rotation.from_quat(quat(reached)).inv() * Rotation.from_quat(orientation)
        ).magnitude()
        position_error = math.dist(xyz(reached), position)
        if position_error > 0.009 or orientation_error > 0.04:
            raise RuntimeError(f"Measured tool pose exceeded tolerance after {stage}")
        return reached

    def approach_seed(self, position, fixture):
        """Bias IK toward the shelf or tray posture tested during commissioning."""
        joints = dict(zip(JOINTS, self.task[f"{fixture}_ik_seed_rad"]))
        joints[JOINTS[0]] = math.atan2(position[1], position[0]) - 0.3
        return joints

    def pick(self, name, object_pose):
        """Approach the observed face, establish suction, and clear the shelf."""
        carton_size = self.scene.items[name]["size"]
        x, y, z = xyz(object_pose)
        board = self.support(object_pose, carton_size)
        face_x = x - carton_size[0] / 2
        # IK targets tool0; the cup tip is self.tip metres ahead along world X.
        pregrasp = [face_x - self.tip - self.task["pregrasp_gap_m"], y, z]
        self.move(pregrasp, SHELF_TOOL_QUAT, "pregrasp", seed=self.approach_seed(pregrasp, "shelf"))
        grasp_position = [face_x - self.tip - self.task["seal_gap_m"], y, z]
        tool_pose = self.move(grasp_position, SHELF_TOOL_QUAT, "approach", straight=True)
        self.phase("suction_on")
        self.suction.require("attach", name)
        carton_in_tool = relative_pose(tool_pose, object_pose)
        original_matrix = self.scene.matrix()
        self.scene.attach(name, carton_in_tool, allow_contact(original_matrix, name, board))
        try:
            # Back away during the upper lift to avoid extending the arm further.
            lift_x = tool_pose.position.x
            if board == "shelf_upper":
                lift_x -= self.task["upper_shelf_lift_backoff_m"]
            lift_position = [
                lift_x,
                tool_pose.position.y,
                tool_pose.position.z + self.task["lift_m"],
            ]
            self.move(lift_position, quat(tool_pose), "lift", straight=True)
        finally:
            # Shelf contact is permitted only while the carton leaves its support.
            self.scene.apply(matrix=original_matrix)
        # Retreat until the back of the carton has cleared the shelf opening.
        shelf = self.fixtures[board]
        shelf_front_x = shelf["position"][0] - shelf["size"][0] / 2
        carton_back_from_tool = x - tool_pose.position.x + carton_size[0] / 2
        retreat_position = [
            shelf_front_x - carton_back_from_tool - self.task["shelf_clearance_m"],
            lift_position[1],
            lift_position[2],
        ]
        self.move(retreat_position, quat(tool_pose), "retreat", straight=True)
        return carton_in_tool

    def place(self, name, local_pose):
        """Place the carton upright in the next slot, using its saved grasp offset."""
        carton_size = self.scene.items[name]["size"]
        slot_x, slot_y = self.slots[len(self.placed)]
        resting_center = [slot_x, slot_y, self.top("tray_base") + carton_size[2] / 2]
        # Inverting the carton rotation in tool0 makes its desired world rotation identity.
        tool_rotation = Rotation.from_quat(quat(local_pose)).inv()
        tool_orientation = tool_rotation.as_quat()
        carton_offset_world = tool_rotation.apply(xyz(local_pose))
        release_position = [
            resting_center[0] - carton_offset_world[0],
            resting_center[1] - carton_offset_world[1],
            resting_center[2] + self.task["release_height_m"] - carton_offset_world[2],
        ]
        preplace_position = [
            release_position[0],
            release_position[1],
            release_position[2] + self.task["preplace_height_m"],
        ]
        self.move(
            preplace_position,
            tool_orientation,
            "transfer",
            seed=self.approach_seed(preplace_position, "tray"),
        )
        tool_pose = self.move(release_position, tool_orientation, "lower", straight=True)
        self.phase("suction_off")
        self.suction.require("release", name)
        self.scene.place(name, pose_at(resting_center))
        self.placed[name] = resting_center
        self.completed_items.append(name)
        self.publish("placed", self.active.order_id, item=name, expected_center_m=resting_center)
        # Reverse the collision-checked descent column to clear the tray rim.
        self.move(preplace_position, quat(tool_pose), "clear_tray", straight=True)

    def run(self, order):
        """Execute the order; motion or scene errors latch the cell's fault state."""
        self.active = order
        self.completed_items = []
        try:
            self.phase("observe")
            self.go_home()
            poses = self.observe(order.items)
            for index, name in enumerate(order.items):
                self.current_item = name
                if index:
                    # The cup has cleared the tray; observe here and go straight to the shelf.
                    self.phase("observe")
                    poses = self.observe([name])
                self.scene.refresh(poses)
                observed = xyz(poses[name])
                self.publish(
                    "detected",
                    order.order_id,
                    item=name,
                    center_m=observed,
                    source=DETECTIONS_TOPIC,
                )
                local_pose = self.pick(name, poses[name])
                self.place(name, local_pose)
            self.phase("return")
            self.go_home()
            self.publish("completed", order.order_id, placed=self.completed_items)
        except ProductUnavailable as exc:
            self.publish(
                "stopped",
                order.order_id,
                phase=self.stage,
                reason=str(exc),
                placed=self.completed_items,
            )
        except (RuntimeError, TimeoutError, ValueError, LookupError) as exc:
            # Preserve the cup state on motion/scene errors. A restart restores
            # body positions and the two scenes together.
            self.faulted = True
            self.ready_pub.publish(Bool(data=False))
            self.publish(
                "failed",
                order.order_id,
                phase=self.stage,
                item=self.current_item,
                reason=str(exc),
                held=self.suction.held,
                placed=self.completed_items,
            )
        finally:
            self.active = None
            self.current_item = None
            self.stage = "idle"

    def serve(self):
        self.wait_until(lambda: self.scene_ready, 60, "MoveIt cell scene")
        self.measured()
        self.wait_for_control()
        self.suction.require("status")
        self.wait_until(self.fresh_frame, 30, "first world-frame detection message")
        self.ready = True
        self.ready_pub.publish(Bool(data=True))
        self.publish("ready", products=list(self.scene.items))
        while rclpy.ok():
            if self.pending is None:
                rclpy.spin_once(self, timeout_sec=0.1)
            else:
                order, self.pending = self.pending, None
                self.run(order)


def main():
    rclpy.init()
    node = OrderNode()
    try:
        node.serve()
    except (KeyboardInterrupt, ExternalShutdownException, InterruptedError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
