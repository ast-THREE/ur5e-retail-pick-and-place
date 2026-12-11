# Cell geometry and motion

The assignment links provide the UR5e model, Gazebo integration, and MoveIt
configuration. Their default world is empty. This project adds the required
retail shelf, three cartons, tray, camera stand, and suction cup around that robot.

## One configuration, two representations

Gazebo needs bodies with mass, inertia, gravity, and contact surfaces. MoveIt
needs collision geometry for the robot and its surroundings. The two programs
keep separate representations of the cell.

[`cell.yaml`](../ros2_ws/src/wipro_cell_bringup/config/cell.yaml) supplies both.
`scene.py` generates the Gazebo SDF, and `scene_publisher.py` creates the MoveIt
collision objects. There are 18 fixed boxes and three dynamic cartons. Box
primitives keep the geometry easy to inspect and inexpensive to check.

The scene publisher applies the nominal product positions once. During an
order, `GraspScene` updates visible product poses, attaches the selected carton,
and records it at the tray after release. Reapplying the initial scene during
that sequence would put the planning objects back on the shelf.

## Bodies and frames

All configured positions and sizes use metres in `world`. The base is at the
origin, and the shelf lies along positive X. Shelf surfaces are 0.32 m and
0.68 m high. The tray deck is 0.24 m high. Cartons are upright and aligned with
the world axes; their exposed front face is on the negative-X side.

Fixtures are static. Cartons have mass and inertia and settle under gravity.
They spawn 1 mm above the nominal support height. For a uniform box of mass
`m` and dimensions `x`, `y`, and `z`, its diagonal inertias are:

```text
Ixx = m(y² + z²)/12
Iyy = m(x² + z²)/12
Izz = m(x² + y²)/12
```

This assumes uniformly distributed contents. It is a simplified model of the
packages used in this simulation.

ROS quaternions use `[x, y, z, w]`. The grasp orientation points the tool's local
+Z axis along world +X toward the shelf. IK targets the `tool0` frame. The cup
tip sits 0.094 m ahead of it, so the executor subtracts that offset when placing
the tip at the detected face.

## IK chooses a configuration

Inverse kinematics finds joint angles for a requested tool position and
orientation. This project uses KDL through MoveIt's `/compute_ik` service,
with collision avoidance enabled and a two-second timeout.

A six-joint arm may have several solutions for the same tool pose. The shelf
and tray seeds favor an elbow-up configuration that leaves room around the
fixtures. `approach_seed` adjusts the shoulder-pan angle for the target's XY
direction. If IK returns an angle a full turn away, `RobotClient.ik` chooses
the equivalent angle nearest the seed within the URDF's physical and soft limits.

The seed guides the numerical solver; it does not guarantee a solution or a
clear route. Planning checks how the arm gets from its measured configuration
to that solution.

## Planning chooses a route

Longer moves to the pregrasp, tray, and observation posture use OMPL's RRTConnect
planner. It searches the space of six joint angles. Collision checking covers
the whole arm and cup, plus the attached carton during transport. The executor
submits at most three planning requests before reporting failure, each allowing
three planner attempts. It retries rejected plans before executing a trajectory.

Short approach, lift, retreat, descent, and tray-clearance moves use Cartesian
interpolation. The requested path has 8 mm steps and collision checks enabled.
The executor requires at least 99.9% completion and checks adjacent joint
changes before execution. Joint timing uses conservative scaling and a
Cartesian link-speed limit of 0.12 m/s.

After each tool-pose move, FK of measured joint feedback checks the reached
pose. The order tolerances are 9 mm in position and 0.04 rad in orientation.
Home is a joint-space goal checked by measured joint convergence. The separate
commissioning check uses 15 mm and 0.05 rad for its tool approaches.

## The carried carton is an obstacle too

The physical grasp and planning attachment have separate jobs. Gazebo creates
a fixed joint after the seal checks pass. MoveIt attaches a box to the cup at
the saved tool-to-carton transform, removing the same product from its world
scene. That box extends 12 mm beyond each face during carrying.

At the start of the lift, the carton is still resting on its shelf. The executor
temporarily allows contact between that carton and its own support board.
It restores the previous collision matrix before retreating. All other
collisions remain checked. The nominal lift is 32 mm; the upper shelf lift also
backs away 80 mm to avoid extending the arm further.

Once the back of the carton clears the shelf front by 45 mm, the arm transfers
to a free tray slot. It lowers along a checked column and releases 18 mm above
the expected resting pose. MoveIt then holds the nominal carton box at that
tray slot, so later orders plan around it. The cup rises along the same column.
For another item in the order, the executor takes a fresh observation from this
tray-clear pose and plans directly back to the shelf. It returns home after the
last placement.

## How the checks support this design

`check-cell` compares MoveIt's actual objects with the configured geometry and
checks that the physical cartons settled. It asks for a goal inside a shelf
board, verifies shelf contact, and confirms planning rejection. That goal is
never executed.

For valid commissioning routes, the check samples the returned path and
interpolates joint states at increments of at most 0.04 rad, then calls MoveIt's
state-validity service. This uses the same collision model as the planner and
checks discrete states. Measured joints and FK verify execution afterward.

The [first commissioning record](../artifacts/cell/README.md) predates the camera
stand and contains 19 objects. The later
[cell regression](../artifacts/perception/cell-regression.json) checks all 21.
Those runs use known approach targets to isolate geometry and control. The
[order scenarios](../artifacts/orders/README.md) exercise camera-guided grasping,
carrying, and release through the public order interface.
