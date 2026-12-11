# Understanding the UR5e baseline

The empty-world check establishes that planning, control, and measured feedback
work before the shelf and perception stack are added. Its recorded results are
in [artifacts/baseline](../artifacts/baseline/README.md).

## Planning and execution

```text
Python motion request
    → MoveIt: robot model, collision checks, OMPL planning
    → timed joint trajectory
    → MoveIt execution action
    → ros2_control trajectory controller
    → gz_ros2_control hardware interface
    → Gazebo joints and physics
    → measured /joint_states back to ROS
```

RViz displays ROS data and planned paths. Gazebo simulates the bodies and
joints. The check sends the trajectory for execution and then reads measured
joint states to verify the arm actually reached the goal. Planning and
execution are separate requests, so their failures can be diagnosed separately.

## Why Docker

The container supplies Ubuntu 24.04 and ROS 2 Jazzy while the development laptop
runs Ubuntu 26.04. It shares the host Linux kernel and mounts the source files
from the repository. The host still supplies display access and graphics devices.

The Dockerfile builds an image: the packaged software environment. Compose
starts a container from it with the required mounts, networking, and display
settings. The development container reads the mounted source; the published
review image also includes the built packages and trained model.

## Robot description and kinematics

URDF describes links, joints, inertia, and visual and collision shapes. Xacro
builds that description from macros and parameters. `ur_type:=ur5e` selects the
official UR5e geometry. SRDF adds planning information, including the
`ur_manipulator` group and pairs of links excluded from self-collision checks.

The project uses a small Xacro wrapper to make the URDF name `ur5e` match the
MoveIt SRDF name and to mount the cup. Links, joints, meshes, and controls come
from the official packages. Gazebo's robot entity is named `ur`; that entity
name serves a different purpose from the URDF/SRDF model name.

A joint goal specifies six angles:

```text
q = [shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3]
```

A Cartesian goal specifies a tool position and orientation in a named frame.
IK finds joint angles for that pose. The planner then looks for a route from
the current angles to the solution. See [cell motion](retail-cell-concepts.md)
for the seeds and collision handling used by complete orders.

## Paths, trajectories, and controllers

OMPL's RRTConnect searches for a feasible geometric path through joint space.
A timed trajectory adds velocities, accelerations, and times suitable for
execution. The baseline check uses 15% velocity and acceleration scaling.

The trajectory controller consumes the timed joint goals. In this setup,
`gz_ros2_control/GazeboSimSystem` connects its commands to simulated joints,
and the joint-state broadcaster publishes feedback. The official UR launch
uses a scaled joint trajectory controller.

URSim emulates a UR controller. This project instead uses Gazebo to simulate
bodies, contact, joints, and sensors, so it runs without a physical robot IP or
a teach-pendant program.

## ROS interfaces and clocks

| Interface | Example in this project |
|---|---|
| Topic | `/joint_states` streams measured joint feedback. |
| Service | `/plan_kinematic_path` returns a plan for a request. |
| Action | `/execute_trajectory` runs a trajectory and supports a result and cancellation. |
| TF | Describes the transforms between the base, tool, and camera frames. |

Gazebo publishes simulation time on `/clock`. ROS nodes with `use_sim_time`
follow it, including its pauses and changes in speed relative to the desktop
clock. Camera frames and TF use that common time. Wall-clock timeouts let the
clients detect stalled requests even while simulation time is paused.

To repeat this stage, use the empty world:

```bash
WIPRO_SCENE=baseline ./scripts/sim.sh up
./scripts/sim.sh check
```

These joint targets were chosen for that world. Use the cell and order checks
for the shelf, camera, and complete task.
