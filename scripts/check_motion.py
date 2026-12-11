#!/usr/bin/env python3
"""Check Gazebo-backed UR5e planning AND execution through MoveIt ROS interfaces.

Reads measured joint states after execution to verify that Gazebo moved the arm.
This standalone script also runs with the upstream empty-world launch.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetMotionPlan
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState


JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class MotionCheck(Node):
    def __init__(self):
        super().__init__(
            "verify_ur5e_motion", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.joints = {}
        self.samples = 0
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.on_joints, qos_profile_sensor_data
        )
        self.planner = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.controllers = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.description = self.create_client(
            GetParameters, "/robot_state_publisher/get_parameters"
        )
        self.execute_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))
        self.samples += 1

    def wait_until(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not predicate():
            if time.monotonic() > deadline:
                raise TimeoutError(f"Timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=0.1)

    def result(self, future, timeout, description):
        self.wait_until(future.done, timeout, description)
        value = future.result()
        if value is None:
            raise RuntimeError(f"No response for {description}")
        return value

    def service(self, client, request, description):
        if not client.wait_for_service(timeout_sec=45):
            raise TimeoutError(f"Service unavailable: {client.srv_name}")
        return self.result(client.call_async(request), 60, description)

    def check_setup(self):
        self.wait_until(
            lambda: all(j in self.joints for j in JOINTS) and self.samples >= 2,
            90,
            "six measured joint states",
        )
        self.wait_until(
            lambda: self.get_clock().now().nanoseconds > 0, 30, "Gazebo simulation clock"
        )
        request = GetParameters.Request(names=["robot_description"])
        response = self.service(self.description, request, "robot description")
        urdf = response.values[0].string_value
        if "gz_ros2_control/GazeboSimSystem" not in urdf:
            raise RuntimeError("Robot is not using the expected Gazebo physics control backend")
        controllers = self.service(self.controllers, ListControllers.Request(), "controller list")
        active = {c.name: c.type for c in controllers.controller if c.state == "active"}
        if "joint_state_broadcaster" not in active:
            raise RuntimeError(f"Joint state broadcaster is not active: {active}")
        if not any("TrajectoryController" in kind for kind in active.values()):
            raise RuntimeError(f"No active trajectory controller: {active}")
        if not self.execute_client.wait_for_server(timeout_sec=45):
            raise TimeoutError("MoveIt trajectory execution action unavailable")
        return {"hardware_plugin": "gz_ros2_control/GazeboSimSystem", "active_controllers": active}

    def move(self, target, name):
        before = {j: self.joints[j] for j in JOINTS}
        request = GetMotionPlan.Request()
        plan_request = request.motion_plan_request
        plan_request.group_name = "ur_manipulator"
        plan_request.pipeline_id = "ompl"
        plan_request.planner_id = "RRTConnectkConfigDefault"
        plan_request.num_planning_attempts = 3
        plan_request.allowed_planning_time = 10.0
        plan_request.max_velocity_scaling_factor = 0.15
        plan_request.max_acceleration_scaling_factor = 0.15
        plan_request.start_state.is_diff = True
        plan_request.start_state.joint_state.name = JOINTS
        plan_request.start_state.joint_state.position = [before[j] for j in JOINTS]
        constraints = Constraints(name=name)
        for joint in JOINTS:
            constraints.joint_constraints.append(
                JointConstraint(
                    joint_name=joint,
                    position=target[joint],
                    tolerance_above=0.005,
                    tolerance_below=0.005,
                    weight=1.0,
                )
            )
        plan_request.goal_constraints = [constraints]
        self.get_logger().info(f"Planning {name}")
        response = self.service(self.planner, request, f"planning {name}").motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"Planning {name} failed: MoveIt code {response.error_code.val}")
        points = response.trajectory.joint_trajectory.points
        if len(points) < 2:
            raise RuntimeError(f"Planning {name} returned fewer than two trajectory points")
        goal = ExecuteTrajectory.Goal(trajectory=response.trajectory)
        handle = self.result(self.execute_client.send_goal_async(goal), 30, "trajectory acceptance")
        if not handle.accepted:
            raise RuntimeError("MoveIt rejected trajectory execution")
        self.get_logger().info(f"Executing {name}: {len(points)} trajectory points")
        started = time.monotonic()
        try:
            execution = self.result(handle.get_result_async(), 120, f"execution {name}")
        except TimeoutError:
            handle.cancel_goal_async()
            raise
        if (
            execution.status != GoalStatus.STATUS_SUCCEEDED
            or execution.result.error_code.val != MoveItErrorCodes.SUCCESS
        ):
            raise RuntimeError(
                f"Execution {name} failed: MoveIt code {execution.result.error_code.val}"
            )
        previous_samples = self.samples
        self.wait_until(
            lambda: self.samples > previous_samples
            and max(abs(self.joints[j] - target[j]) for j in JOINTS) < 0.03,
            20,
            "measured joints reaching target",
        )
        measured = {j: self.joints[j] for j in JOINTS}
        movement = max(abs(measured[j] - before[j]) for j in JOINTS)
        if movement < 0.1:
            raise RuntimeError(f"Insufficient measured motion: {movement:.4f} rad")
        return {
            "name": name,
            "planning_error_code": response.error_code.val,
            "execution_error_code": execution.result.error_code.val,
            "execution_action_status": execution.status,
            "trajectory_points": len(points),
            "planning_time_s": response.planning_time,
            "execution_wall_time_s": round(time.monotonic() - started, 3),
            "before_rad": before,
            "target_rad": target,
            "measured_rad": measured,
            "max_target_error_rad": max(abs(measured[j] - target[j]) for j in JOINTS),
            "max_measured_movement_rad": movement,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("artifacts/baseline/motion-check.json"))
    args = parser.parse_args()
    report = {
        "checked_at_utc": datetime.now(timezone.utc).isoformat(),
        "success": False,
        "motions": [],
    }
    rclpy.init()
    node = MotionCheck()
    try:
        report.update(node.check_setup())
        initial = {j: node.joints[j] for j in JOINTS}
        outward = dict(initial)
        outward["shoulder_pan_joint"] += 0.35
        outward["elbow_joint"] -= 0.5
        outward["wrist_1_joint"] += 0.25
        report["motions"].append(node.move(outward, "outward"))
        report["motions"].append(node.move(initial, "return_to_start"))
        report["joint_state_samples"] = node.samples
        report["simulation_time_s"] = node.get_clock().now().nanoseconds / 1e9
        report["success"] = True
    except Exception as exc:
        report["error"] = str(exc)
        node.get_logger().error(str(exc))
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
        node.destroy_node()
        rclpy.shutdown()
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
