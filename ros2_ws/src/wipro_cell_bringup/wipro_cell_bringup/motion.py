"""MoveIt requests and measured joint feedback shared by the task and checks."""

import time
import math
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanResponse,
    MoveItErrorCodes,
    RobotState,
)
from moveit_msgs.srv import (
    GetCartesianPath,
    GetMotionPlan,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from rcl_interfaces.srv import GetParameters

JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
SIM_CONTROLLER = "scaled_joint_trajectory_controller"


class RobotClient(Node):
    """Plan and execute motions while continuing to process ROS callbacks."""

    def __init__(self, name="cell_motion_client"):
        super().__init__(name, parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.joints = {}
        self.samples = 0
        self.joint_subscription = self.create_subscription(
            JointState, "/joint_states", self.on_joints, qos_profile_sensor_data
        )
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self.validity_client = self.create_client(GetStateValidity, "/check_state_validity")
        self.cartesian_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.execute_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.control_client = ActionClient(
            self, FollowJointTrajectory, f"/{SIM_CONTROLLER}/follow_joint_trajectory"
        )
        self.controllers_client = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.description_client = self.create_client(
            GetParameters, "/robot_state_publisher/get_parameters"
        )
        self.joint_limits = None

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))
        self.samples += 1

    def wait_until(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=0.1)
        if not rclpy.ok():
            raise InterruptedError(f"ROS shutdown while waiting for {description}")

    def result(self, future, timeout, description):
        """Wait for a service or action result without blocking subscriptions."""
        self.wait_until(future.done, timeout, description)
        result = future.result()
        if result is None:
            raise RuntimeError(f"No response for {description}")
        return result

    def service(self, client, request, description, timeout=45):
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f"Service unavailable: {client.srv_name}")
        return self.result(client.call_async(request), timeout, description)

    def measured(self):
        """Return all six joint angles after feedback and the clock are available."""
        self.wait_until(
            lambda: all(j in self.joints for j in JOINTS) and self.samples > 1,
            90,
            "measured joint positions",
        )
        self.wait_until(lambda: self.get_clock().now().nanoseconds > 0, 30, "simulation clock")
        return {j: self.joints[j] for j in JOINTS}

    def wait_for_control(self):
        """Joint feedback can arrive before the trajectory controller is active."""
        self.wait_until(self.control_client.server_is_ready, 45, f"{SIM_CONTROLLER} action")
        checked_at = 0.0

        def active():
            nonlocal checked_at
            if time.monotonic() - checked_at < 0.25:
                return False
            status = self.service(
                self.controllers_client,
                ListControllers.Request(),
                "controller activation",
                timeout=3,
            )
            checked_at = time.monotonic()
            return any(c.name == SIM_CONTROLLER and c.state == "active" for c in status.controller)

        self.wait_until(active, 15, f"active {SIM_CONTROLLER}")

    @staticmethod
    def state(joints):
        state = RobotState(is_diff=True)
        state.joint_state.name = JOINTS
        state.joint_state.position = [float(joints[j]) for j in JOINTS]
        return state

    def fk(self, joints=None, link="tool0", frame="world"):
        """Get a link's pose from the given joints, or the latest measured joints."""
        request = GetPositionFK.Request()
        request.header.frame_id = frame
        request.fk_link_names = [link]
        request.robot_state = self.state(joints or self.measured())
        response = self.service(self.fk_client, request, "forward kinematics")
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"FK failed: {response.error_code.val}")
        return response.pose_stamped[0].pose

    def read_joint_limits(self):
        """Read the URDF's physical limits, narrowed by any safety limits."""
        request = GetParameters.Request(names=["robot_description"])
        response = self.service(self.description_client, request, "joint limits")
        robot = ET.fromstring(response.values[0].string_value)
        limits = {}
        for joint in robot.findall("joint"):
            name = joint.attrib["name"]
            if name not in JOINTS:
                continue
            limit = joint.find("limit")
            safety = joint.find("safety_controller")
            lower = float(limit.attrib["lower"])
            upper = float(limit.attrib["upper"])
            if safety is not None:
                lower = max(lower, float(safety.attrib.get("soft_lower_limit", lower)))
                upper = min(upper, float(safety.attrib.get("soft_upper_limit", upper)))
            limits[name] = (lower, upper)
        return limits

    def ik(self, position, orientation, avoid_collisions=True, seed=None):
        """Solve a tool0 pose in world, using the seed to guide the joint posture."""
        request = GetPositionIK.Request()
        ik_request = request.ik_request
        ik_request.group_name = "ur_manipulator"
        ik_request.ik_link_name = "tool0"
        ik_request.avoid_collisions = avoid_collisions
        ik_request.timeout.sec = 2
        reference = seed or self.measured()
        ik_request.robot_state = self.state(reference)

        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, position)
        (
            pose.pose.orientation.x,
            pose.pose.orientation.y,
            pose.pose.orientation.z,
            pose.pose.orientation.w,
        ) = map(float, orientation)
        ik_request.pose_stamped = pose
        response = self.service(self.ik_client, request, "inverse kinematics")
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                f"IK failed ({response.error_code.val}) at {position}, collision_check={avoid_collisions}"
            )

        solution = response.solution.joint_state
        values = dict(zip(solution.name, solution.position))
        if self.joint_limits is None:
            self.joint_limits = self.read_joint_limits()

        # A full turn gives an equivalent pose. Choose the angle nearest the seed
        # while keeping every joint inside its configured limits.
        target = {}
        for joint in JOINTS:
            lower, upper = self.joint_limits[joint]
            equivalents = []
            for turn in range(-2, 3):
                angle = values[joint] + turn * 2 * math.pi
                if lower <= angle <= upper:
                    equivalents.append(angle)
            if not equivalents:
                raise RuntimeError(f"IK result outside configured limits: {joint}")
            target[joint] = min(equivalents, key=lambda angle: abs(angle - reference[joint]))
        return target

    def validity(self, joints):
        return self.service(
            self.validity_client,
            GetStateValidity.Request(robot_state=self.state(joints), group_name="ur_manipulator"),
            "state collision check",
        )

    def plan(self, target, name, allowed_time=10.0, scaling=0.15):
        """Plan from measured joints to a joint goal using the UR OMPL setup."""
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name, motion.pipeline_id = "ur_manipulator", "ompl"
        # Leaving planner_id empty selects the UR configuration's RRTConnect.
        motion.start_state = self.state(self.measured())
        motion.allowed_planning_time, motion.num_planning_attempts = allowed_time, 3
        motion.max_velocity_scaling_factor = float(scaling)
        motion.max_acceleration_scaling_factor = float(scaling)
        goal = Constraints(name=name)
        goal.joint_constraints = [
            JointConstraint(
                joint_name=j,
                position=float(target[j]),
                tolerance_above=0.003,
                tolerance_below=0.003,
                weight=1.0,
            )
            for j in JOINTS
        ]
        motion.goal_constraints = [goal]
        self.get_logger().info(f"Planning {name}")
        return self.service(self.plan_client, request, f"planning {name}").motion_plan_response

    def cartesian(self, position, orientation, name):
        """Require the entire collision-checked straight segment before moving."""
        waypoint = Pose()
        waypoint.position.x, waypoint.position.y, waypoint.position.z = map(float, position)
        (
            waypoint.orientation.x,
            waypoint.orientation.y,
            waypoint.orientation.z,
            waypoint.orientation.w,
        ) = map(float, orientation)
        request = GetCartesianPath.Request(
            start_state=self.state(self.measured()),
            group_name="ur_manipulator",
            link_name="tool0",
            waypoints=[waypoint],
            max_step=0.008,
            jump_threshold=0.0,
            revolute_jump_threshold=0.16,
            avoid_collisions=True,
            max_velocity_scaling_factor=0.16,
            max_acceleration_scaling_factor=0.16,
            cartesian_speed_limited_link="tool0",
            max_cartesian_speed=0.12,
        )
        request.header.frame_id = "world"
        result = self.service(self.cartesian_client, request, f"Cartesian path for {name}")
        trajectory = result.solution.joint_trajectory
        if (
            result.error_code.val != MoveItErrorCodes.SUCCESS
            or result.fraction < 0.999
            or len(trajectory.points) < 2
        ):
            raise RuntimeError(
                f"Cartesian path for {name} reached {result.fraction:.1%}, error {result.error_code.val}"
            )
        # Bound the executed joint steps independently of the distro's jump filter.
        for previous, current in zip(trajectory.points, trajectory.points[1:]):
            largest_step = max(
                abs(current_angle - previous_angle)
                for previous_angle, current_angle in zip(previous.positions, current.positions)
            )
            if largest_step > 0.17:
                raise RuntimeError(f"Joint discontinuity in Cartesian path for {name}")
        plan = MotionPlanResponse(trajectory=result.solution, error_code=result.error_code)
        target = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        return plan, target

    def cancel_late_goal(self, future):
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
                self.get_logger().warning("Requested cancellation of a late-accepted trajectory")
        except Exception as exc:
            self.get_logger().warning(f"Late trajectory cancellation failed: {exc}")

    def execute(self, plan, target, name):
        """Execute a successful plan and confirm fresh feedback reaches the target."""
        if plan.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"Plan failed for {name}: {plan.error_code.val}")
        self.wait_for_control()
        if not self.execute_client.wait_for_server(timeout_sec=30):
            raise TimeoutError("Trajectory execution server unavailable")
        before = self.measured()
        self.get_logger().info(f"Executing {name}")
        sent = self.execute_client.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=plan.trajectory)
        )
        try:
            handle = self.result(sent, 30, "execution acceptance")
        except TimeoutError:
            sent.add_done_callback(self.cancel_late_goal)
            raise
        if not handle.accepted:
            raise RuntimeError(f"Execution rejected for {name}")
        started = time.monotonic()
        try:
            result = self.result(handle.get_result_async(), 120, f"execution {name}")
        except TimeoutError:
            self.result(handle.cancel_goal_async(), 10, "execution cancellation")
            raise
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code.val != MoveItErrorCodes.SUCCESS
        ):
            raise RuntimeError(f"Execution failed for {name}: {result.result.error_code.val}")
        last_sample = self.samples
        self.wait_until(
            lambda: self.samples > last_sample
            and max(abs(self.joints[j] - target[j]) for j in JOINTS) < 0.03,
            15,
            "joint target convergence",
        )
        measured = self.measured()
        return {
            "name": name,
            "planning_error_code": plan.error_code.val,
            "execution_error_code": result.result.error_code.val,
            "planning_time_s": plan.planning_time,
            "execution_wall_time_s": round(time.monotonic() - started, 3),
            "trajectory_points": len(plan.trajectory.joint_trajectory.points),
            "before_rad": before,
            "target_rad": target,
            "measured_rad": measured,
            "max_target_error_rad": max(abs(measured[j] - target[j]) for j in JOINTS),
        }
