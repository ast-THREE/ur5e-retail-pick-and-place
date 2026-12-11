"""Check shared geometry, blocked goals, and four known tool approaches.

Known targets isolate reachability from perception. Gazebo poses measure settling.
"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import MoveItErrorCodes, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
import rclpy

from .motion import JOINTS, RobotClient
from .scene import load_scene


def scene_objects(node):
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    request = GetPlanningScene.Request()
    request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    response = node.service(client, request, "planning scene contents")
    return {obj.id: obj for obj in response.scene.world.collision_objects}


def check_geometry(node, scene):
    expected = scene["static_boxes"] + scene["items"]
    expected_ids = {obj["id"] for obj in expected}
    node.wait_until(
        lambda: expected_ids <= scene_objects(node).keys(), 60, "retail collision objects"
    )
    actual = scene_objects(node)
    errors = []
    for obj in expected:
        collision = actual[obj["id"]]
        position = collision.primitive_poses[0].position
        # MoveIt can normalize primitive poses into the object's global pose.
        offset = collision.pose.position
        measured = [position.x + offset.x, position.y + offset.y, position.z + offset.z]
        delta = max(abs(a - b) for a, b in zip(measured, obj["position"]))
        dims = list(collision.primitives[0].dimensions)
        if dims != obj["size"] or delta > 1e-6:
            raise RuntimeError(
                f"MoveIt geometry differs from scene config: {obj['id']}, {dims}, {measured}"
            )
        errors.append({"id": obj["id"], "max_position_error_m": delta, "size_m": dims})
    return errors


def gazebo_items(scene):
    # CLI JSON is ground truth for checking that products actually settled.
    result = subprocess.run(
        [
            "gz",
            "topic",
            "-e",
            "-n",
            "1",
            "--json-output",
            "-t",
            f"/world/{scene['world_name']}/pose/info",
        ],
        capture_output=True,
        text=True,
        timeout=20,
        check=True,
    )
    message = first_gazebo_message(result.stdout)
    poses = {p["name"]: p for p in message.get("pose", [])}
    result = []
    for item in scene["items"]:
        p = poses[item["id"]]["position"]
        measured = [p.get(axis, 0.0) for axis in ("x", "y", "z")]
        error = max(abs(a - b) for a, b in zip(measured, item["position"]))
        if error > 0.004:
            raise RuntimeError(f"Item has not settled on its shelf: {item['id']}: {measured}")
        result.append(
            {"id": item["id"], "measured_position_m": measured, "max_nominal_error_m": error}
        )
    return result


def first_gazebo_message(output):
    """Read one JSON message; gz topic can emit extra frames before -n 1 stops it."""
    message, _ = json.JSONDecoder().raw_decode(output.lstrip())
    return message


def validate_trajectory(node, trajectory):
    """Check MoveIt validity at returned and interpolated joint states."""
    points = trajectory.joint_trajectory.points
    names = trajectory.joint_trajectory.joint_names
    checks = 0
    previous = None
    for point in points:
        current = dict(zip(names, point.positions))
        steps = (
            1
            if previous is None
            else max(1, math.ceil(max(abs(current[j] - previous[j]) for j in JOINTS) / 0.04))
        )
        for step in range(1, steps + 1):
            q = (
                current
                if previous is None
                else {j: previous[j] + (current[j] - previous[j]) * step / steps for j in JOINTS}
            )
            validity = node.validity(q)
            checks += 1
            if not validity.valid:
                pairs = [(c.contact_body_1, c.contact_body_2) for c in validity.contacts]
                raise RuntimeError(f"Returned trajectory contains collision: {pairs}")
        previous = current
    if checks < 2:
        raise RuntimeError("Trajectory contains insufficient states")
    return checks


def negative_collision_check(node):
    # Deliberately ask for the flange inside an actual shelf board. IK alone can
    # solve geometry when collision avoidance is disabled; planning must reject it.
    orientation = [0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5)]
    safe_seed = node.ik([0.43, -0.21, 0.41], orientation)
    target = node.ik([0.62, 0.0, 0.6675], orientation, avoid_collisions=False, seed=safe_seed)
    validity = node.validity(target)
    contacts = [(c.contact_body_1, c.contact_body_2) for c in validity.contacts]
    if validity.valid or not any("shelf" in a or "shelf" in b for a, b in contacts):
        raise RuntimeError(f"Expected shelf collision was not detected: {contacts}")
    plan = node.plan(target, "deliberately_blocked_shelf_goal", allowed_time=2.0)
    if plan.error_code.val == MoveItErrorCodes.SUCCESS:
        raise RuntimeError("MoveIt unexpectedly accepted a goal intersecting the shelf")
    return {
        "collision_detected": True,
        "contacts": contacts,
        "planning_error_code": plan.error_code.val,
        "executed": False,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("artifacts/cell/cell-check.json"))
    parser.add_argument("--plan-only", action="store_true")
    args = parser.parse_args()
    path = Path(get_package_share_directory("wipro_cell_bringup")) / "config/cell.yaml"
    scene = load_scene(path)
    report = {
        "checked_at_utc": datetime.now(timezone.utc).isoformat(),
        "success": False,
        "scope": "commissioning with known scene; no perception or grasping",
        "motions": [],
    }
    rclpy.init()
    node = RobotClient("verify_retail_cell")
    try:
        initial = node.measured()
        report["collision_geometry"] = check_geometry(node, scene)
        report["settled_items_before"] = gazebo_items(scene)
        current_validity = node.validity(initial)
        if not current_validity.valid:
            raise RuntimeError(f"Initial robot state is in collision: {current_validity.contacts}")
        report["negative_check"] = negative_collision_check(node)
        for waypoint in scene["approaches"]:
            target = node.ik(waypoint["position"], waypoint["orientation"])
            plan = node.plan(target, waypoint["id"])
            if plan.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(f"Planning {waypoint['id']} failed: {plan.error_code.val}")
            count = validate_trajectory(node, plan.trajectory)
            if args.plan_only:
                motion = {"name": waypoint["id"], "executed": False}
            else:
                motion = node.execute(plan, target, waypoint["id"])
                pose = node.fk()
                actual = [pose.position.x, pose.position.y, pose.position.z]
                error = math.dist(actual, waypoint["position"])
                if error > 0.015:
                    raise RuntimeError(f"Measured tool pose error too large: {error} m")
                measured_q = [
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                ]
                dot = abs(sum(a * b for a, b in zip(measured_q, waypoint["orientation"])))
                angle_error = 2 * math.acos(min(1.0, dot))
                if angle_error > 0.05:
                    raise RuntimeError(
                        f"Measured tool orientation error too large: {angle_error} rad"
                    )
                motion.update(
                    {
                        "measured_tool_position_m": actual,
                        "tool_position_error_m": error,
                        "measured_tool_orientation_xyzw": measured_q,
                        "tool_orientation_error_rad": angle_error,
                    }
                )
            motion.update(
                {
                    "collision_checked_states": count,
                    "requested_tool_position_m": waypoint["position"],
                }
            )
            report["motions"].append(motion)
        if not args.plan_only:
            plan = node.plan(initial, "return_to_start")
            count = validate_trajectory(node, plan.trajectory)
            motion = node.execute(plan, initial, "return_to_start")
            motion["collision_checked_states"] = count
            report["motions"].append(motion)
        report["settled_items_after"] = gazebo_items(scene)
        report["joint_state_samples"] = node.samples
        report["success"] = True
    except Exception as exc:
        report["error"] = str(exc)
        node.get_logger().error(str(exc))
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        summary = {
            "success": report["success"],
            "output": str(args.output),
            "collision_objects": len(report.get("collision_geometry", [])),
            "negative_check": report.get("negative_check"),
            "motions": [
                {
                    key: motion[key]
                    for key in (
                        "name",
                        "tool_position_error_m",
                        "tool_orientation_error_rad",
                        "max_target_error_rad",
                        "collision_checked_states",
                    )
                    if key in motion
                }
                for motion in report["motions"]
            ],
        }
        if "error" in report:
            summary["error"] = report["error"]
        print(json.dumps(summary, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if report["success"] else 1
