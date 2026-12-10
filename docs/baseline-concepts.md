# Understanding the UR5e baseline

## The data flow we are verifying

```text
Python motion request
        |
        v
MoveIt move_group: robot model + collision checking + OMPL planning
        |
        v
Timed joint trajectory
        |
        v
MoveIt trajectory execution -> ros2_control trajectory controller
        |
        v
gz_ros2_control hardware interface -> Gazebo physics -> simulated joints
        |
        +---- measured /joint_states ----> MoveIt and robot_state_publisher
```

RViz visualizes ROS data and planned paths. Gazebo simulates the physical world.
A robot animation in RViz can happen without execution in Gazebo. Our check
therefore verifies the Gazebo backend, executes through MoveIt, and measures
the joint positions afterward.

## Why Docker

ROS distributions target particular operating-system versions. Jazzy's Ubuntu
binary packages target Ubuntu 24.04. The container supplies that user-space
environment while sharing the host Linux kernel. Our Ubuntu 26.04 host handles
the physical computer and desktop. Files are mounted from the host repository,
so they survive container recreation.

An image is the packaged environment. A container is a running instance of
that image. The Dockerfile describes how to build the image; Compose records
how to run it, including display access, devices, networking, and mounted files.
Graphics drivers and display access are host dependencies even with Docker.

## Robot description, kinematics, and collision geometry

URDF describes links, joints, their relationships, and inertial, visual, and
collision geometry. Xacro generates URDF from reusable macros and parameters;
`ur_type:=ur5e` selects the appropriate official robot configuration.

SRDF adds planning semantics, such as the `ur_manipulator` planning group and
collision exclusions. Neither format is a perception system or a motion
planner. When we add a gripper, its geometry and tool frame must be represented
consistently in the simulator and planning model.

URDF and SRDF must refer to the same robot name. We found that the official
Jazzy simulation launch names its URDF `ur`, while its MoveIt launch generates
an SRDF named `ur5e`. Our small Xacro wrapper sets the top-level URDF name to
`ur5e` and includes the upstream model. This removes the mismatch while reusing
the official robot definition. The Gazebo entity can still be named `ur`;
that simulator entity identifier is distinct from the URDF/SRDF model name.

The UR5e arm has six actuated joints. A joint-space goal specifies six angles:

```text
q = [shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3]
```

A Cartesian goal specifies the end-effector position and orientation relative
to a frame. Inverse kinematics finds joint angles that achieve that pose. There
may be multiple solutions or none. A reachable goal alone does not establish
that a collision-free path to it exists.

## What MoveIt does

The planning scene combines the robot state and collision geometry. A planning
pipeline checks the request, invokes a planner, and processes the result.
OMPL supplies sampling-based planners; this baseline requests RRTConnect.
RRTConnect searches for a feasible path and does not promise the shortest path.

A geometric path is a sequence through configuration space. Execution also
needs timing that respects velocity and acceleration limits. A trajectory
therefore associates joint positions and other motion quantities with times.
The smoke check scales velocity and acceleration to 15% of configured limits.

We intentionally request planning and execution separately, making failures
observable: failure to find a plan differs from failure to execute a valid plan.

## What ros2_control does

ros2_control connects controllers to hardware interfaces. In simulation,
`gz_ros2_control/GazeboSimSystem` supplies a hardware interface backed by Gazebo.
The trajectory controller consumes timed joint goals and commands the simulated
joints. The joint-state broadcaster publishes state feedback.

MoveIt is not directly assigning Gazebo object poses in this baseline. The
execution path goes through the controller and simulated hardware interface.
The official Jazzy UR launch uses a scaled trajectory controller; its simulator
configuration does not require a real robot's external speed-scaling signal.

URSim and Gazebo serve different purposes. URSim emulates a UR robot controller;
Gazebo simulates bodies, joints, contacts, and sensors. This setup uses Gazebo
and does not require a physical robot IP, teach-pendant program, or URSim VM.

## Topics, services, actions, and time

- A topic carries a stream: `/joint_states` is continuous feedback.
- A service has a request and response: `/plan_kinematic_path` returns a plan.
- An action represents longer-running work with a result and cancellation:
  `/execute_trajectory` executes a trajectory.
- `tf` represents the changing relationships between coordinate frames.

Gazebo publishes `/clock`, bridged into ROS. Nodes using simulation time follow
that clock. The simulator may run faster or slower than real time, and its clock
stops when paused. Wall-clock timeouts in our verifier still detect a stalled
simulation. Consistent simulation timestamps become especially important when
transforming camera observations into the robot frame.

## How to explain this checkpoint in an interview

“I used the official UR5e description and Gazebo integration inside an Ubuntu
24.04/ROS 2 Jazzy container. MoveIt uses the robot model and collision scene to
plan a trajectory. Execution goes through a ros2_control trajectory controller
and the Gazebo hardware interface. I verified both stages separately and checked
the measured joint positions after moving out and returning. RViz is the
visualizer; Gazebo provides the simulated physics.”

Add the measured outcome from `artifacts/baseline/motion-check.json` after the
check passes. Do not claim that this initial empty-world check demonstrates
vision, grasping, shelf collision avoidance, or order fulfillment.
