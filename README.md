# UR5e vision-guided pick-and-place

Wipro robotics assignment. Send a product list on `/order` to pick cartons
from a retail shelf and place them in a tray. A trained CPU model locates the
cartons from a fixed RGB-D camera. MoveIt plans for the official UR5e and its
suction cup, and Gazebo simulates the grasp, transport, and release.

- [Demo video](artifacts/demo/ur5e-demo.mp4)
- [Technical report](output/pdf/ur5e-technical-report.pdf)
- [Order verification](artifacts/orders/README.md)
- [Run the published Docker image](docs/container-review.md)

## Run a three-product order

Use an x86-64 Linux desktop with Docker Engine, the Compose plugin, X11 or
XWayland, and `xauth`. From the clone, run:

```bash
./scripts/sim.sh up
```

After Gazebo opens:

```bash
./scripts/sim.sh focus
./scripts/sim.sh exec ros2 topic echo /order_status
```

From another terminal, confirm `data: true` on the readiness topic and submit:

```bash
./scripts/sim.sh exec ros2 topic echo /cell/orders_ready std_msgs/msg/Bool \
  --qos-durability transient_local --filter 'm.data' --once --timeout 60
./scripts/sim.sh exec ros2 topic pub --once /order std_msgs/msg/String \
  '{data: "{\"order_id\":\"demo-001\",\"items\":[\"cereal_box\",\"tea_box\",\"juice_carton\"]}"}'
```

Watch Gazebo and the status topic. A successful order ends with
`{"event":"completed",...}` after the robot clears the tray and returns to its
observation posture. Restart with `./scripts/sim.sh up` to restock.

## Reproduce verification

Run these in sequence. Each `up` resets the physical cell and builds the ROS overlay.

```bash
./scripts/sim.sh up
./scripts/sim.sh check-orders nominal
./scripts/sim.sh up
./scripts/sim.sh check-orders shifted
./scripts/sim.sh up
./scripts/sim.sh check-orders split
```

All three scenarios check MoveIt's attached body during transport, measure lift
and final placement against independent Gazebo poses, and verify release.
The shifted scenario moves tea on the shelf and changes the order sequence.
The split scenario places one carton, then two more on a separate order
without restocking.
The nominal scenario also exercises missing stock, an invalid ID, duplicate
products, and suction requests while paused and away from the carton. The
checks also cover busy-order and accepted-ID replay rejection. Run the test
commands from a fresh simulation because they drive the arm and consume stock.

To check order failure handling without moving the robot:

```bash
./scripts/sim.sh exec python3 -m unittest discover -s /workspace/ros2_ws/src/wipro_cell_bringup/test
```

## Environment

- Host: Linux with Docker Engine and Docker Compose; tested host details and
  results are recorded in `artifacts/baseline/` after verification.
- Container: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2.
- Robot: official Universal Robots `ur_simulation_gz`, `ur_description`, and
  `ur_moveit_config` binary packages, with `ur_type:=ur5e`.
- Cell: `wipro_cell_bringup` composes the official launches, creates both
  world representations, and coordinates orders.
- Perception: `wipro_perception` groups synchronized camera frames, runs the
  trained OpenCV random forest, and projects the detected product faces into
  the planning frame.
- Gripper: `wipro_suction` supplies the URDF cup and Gazebo system plugin.
- Graphics: X11 or XWayland. The launcher uses Mesa/DRI when `/dev/dri` exists;
  software rendering is available. An NVIDIA container runtime is not required.

## Start

On an Ubuntu host that does not yet have Docker, run this once **from a normal
desktop terminal**, as your regular user:

```bash
bash scripts/install-docker.sh
```

The installer follows Docker's official Ubuntu repository procedure, waits for
other APT activity, starts Docker, and adds your user to the Docker group. It
also grants your user access to the current Docker socket so an already-open
Codex session can continue without logging out. After a Docker restart, a new
login may be needed for the group membership to take effect.

From the repository root:

```bash
./scripts/sim.sh build
./scripts/sim.sh up
./scripts/sim.sh status
./scripts/sim.sh logs -f
```

Gazebo and RViz should open on your desktop. `Ctrl+C` in the log viewer leaves
the simulation running. `up` builds the ROS overlay and recreates the container
so edits to launch files take effect. The default command is:

```bash
ros2 launch wipro_cell_bringup cell.launch.py
```

The launcher copies the current display's X11 authorization into an ignored
runtime file. It does not require disabling X11 access control with `xhost +`.
The container uses the host UID/GID to preserve ownership of repository files.

The package's `urdf/ur5e.urdf.xacro` is a small wrapper around the official robot description.
It makes the URDF robot name `ur5e` agree with the official Jazzy MoveIt SRDF.
The stock launch otherwise names the URDF `ur` and emits a semantic-name mismatch.
Robot links, inertial data, meshes, joints, and control configuration remain
provided by the official packages. The wrapper also mounts the suction cup
on the official `tool0` frame.

## Order and gripper interfaces

| ROS topic | Contract |
|---|---|
| `/order` | `std_msgs/String` containing JSON with an `items` array. Use the exact IDs shown above. The optional `order_id` correlates feedback and is assigned by the node if omitted. |
| `/order_status` | JSON in `std_msgs/String`. Use `order_id` to track acceptance, phases, detections, placement, and terminal results. |
| `/cell/orders_ready` | Latched `std_msgs/Bool`. Readiness requires the planning scene, active trajectory controller, suction connection and a recent detector frame. Faults clear readiness. |
| `/cell/suction/command` and `/cell/suction/state` | Token-matched `std_msgs/String` actuation and acknowledgment bridged through `ros_gz_bridge`. The order executor owns the gripper during a run. |

The executor checks stock before it starts an order and observes each item
again before picking it. Unknown, duplicate, already placed, and overlapping
orders receive a rejection status. Missing stock produces `stopped`.
A missing or stale detector stream during an order produces `failed`, as do
motion, seal, and scene errors. The status includes the latest acknowledged
grasp state. A motion timeout requests cancellation when it can obtain the
action goal handle. Use `./scripts/sim.sh up` after a fault to reset the
arm, stock, tray occupancy and accepted IDs together.

## Verify the retail cell

Once the launch has initialized:

```bash
./scripts/sim.sh check-cell
./scripts/sim.sh focus
```

The cell check verifies:

1. MoveIt collision objects match the shared scene configuration, including
   the camera stand and housing.
2. The three dynamic Gazebo products have settled on their supporting shelves.
3. A deliberate shelf-intersecting goal is detected and rejected; it is never executed.
4. IK solves four 6D tool poses: cereal, tea, juice, and tray approaches.
5. MoveIt plans each route; an independent check tests returned and interpolated
   joint states for collision at a maximum 0.04-rad joint increment.
6. The robot executes each route and returns to its starting configuration.
7. Measured joint feedback and forward kinematics reach the requested pose
   within 15 mm and 0.05 rad orientation error. Actual results are recorded.
8. Products remain on their shelves after the robot moves.

The sampled trajectory check is not a continuous collision proof or a real-robot
safety certificate. These are commissioning goals for a known scene. They are
not camera-derived grasp targets and do not demonstrate a pick.

Evidence is saved in `artifacts/cell/cell-check.json`.

## Scene configuration

Edit `ros2_ws/src/wipro_cell_bringup/config/cell.yaml` to change dimensions,
product masses, colors, or poses. The same file supplies both Gazebo SDF and
MoveIt collision boxes. All measurements use SI units in the `world` frame.
Products have box inertias calculated from their dimensions and masses.

The launch generates its SDF in `.runtime/home/.ros/wipro_cell/retail_cell.sdf`.
The collision node applies the scene once through `/apply_planning_scene` and
publishes latched readiness on `/cell/scene_ready`. It does not continually
overwrite object positions, which would undo later perception and grasp updates.

Restart the cell with `./scripts/sim.sh up` to reset Gazebo, MoveIt, and the
executor together. Gazebo's GUI reset resets the simulation without
reinitializing the rest of the ROS stack.

## Camera and learned perception

With the cell in its default arrangement and the arm at its start pose:

```bash
./scripts/sim.sh check-camera
./scripts/sim.sh exec ros2 topic echo /cell/detections --once
./scripts/sim.sh check-perception
./scripts/sim.sh check-vision-motion --item cereal_box
```

The camera check projects three known face points into the image and measures
their actual depth. The live detector check moves the cartons, verifies
their new coordinates and the absence of a removed product, then restores
the scene. Run these commands separately from any arm motion.
`check-vision-motion` uses an observed product face to plan a 17 cm standoff
approach and return. It expects the default layout and stops if a product has
moved away from its collision object.

| ROS topic | Data |
|---|---|
| `/cell/camera/rgb/image_raw` | 640 × 480 color image |
| `/cell/camera/depth/image_raw` | Pixel-aligned `32FC1` axial depth in metres |
| `/cell/camera/camera_info` | Calibrated pinhole intrinsics |
| `/cell/detections` | Time-stamped `vision_msgs/Detection3DArray` in `world`, including product IDs, center poses, and dimensions |
| `/cell/camera/detections_overlay` | Detector overlay for an image viewer |
| `/cell/perception_markers` | RViz markers at estimated front-face centers |

The trained model is in `ros2_ws/src/wipro_perception/models/`. A clean launch
loads the model automatically when it is present. To reproduce training in
the same Docker environment:

```bash
./scripts/sim.sh collect-data
./scripts/sim.sh train-detector
./scripts/sim.sh up
./scripts/sim.sh check-perception
```

The collector uses simulator truth to label pixels and saves RGB, depth, and
masks under `.runtime/perception-data/`. It runs only during explicit dataset
capture. The detection node takes image, depth, calibration, and TF messages
and uses the configured package dimensions. Model metrics, camera samples,
and live verification records are in `artifacts/perception/`.

## Reproduce the earlier empty-world baseline

```bash
WIPRO_SCENE=baseline ./scripts/sim.sh up
./scripts/sim.sh check
./scripts/sim.sh versions
```

The baseline check uses ROS interfaces rather than clicking RViz:

1. Wait for all six measured joint states and active controllers.
2. Verify the URDF uses `gz_ros2_control/GazeboSimSystem`, rather than fake hardware.
3. Request an OMPL plan from MoveIt's `/plan_kinematic_path` service.
4. Execute the returned trajectory through `/execute_trajectory`.
5. Confirm `/joint_states` actually changes and reaches the target within
   0.03 rad (about 1.7 degrees).
6. Plan and execute a return to the starting configuration.

This earlier check is intended for the empty baseline world. It bends the elbow and
rotates the base at 15% velocity/acceleration scaling. Reassess these targets
when adding the shelf or changing the robot mounting.

Evidence is saved to `artifacts/baseline/motion-check.json`; installed package
versions, the image ID, and runtime versions are recorded alongside it.
The ROS base image is pinned by digest. The build captures exact installed package versions, but subsequent
builds can resolve newer APT packages unless the same built image is reused.

## Work inside the container

```bash
./scripts/sim.sh shell
./scripts/sim.sh exec ros2 node list
./scripts/sim.sh exec ros2 control list_controllers
./scripts/sim.sh exec ros2 topic hz /joint_states
./scripts/sim.sh exec glxinfo -B
```

`/workspace` is a bind mount of this repository. Future ROS packages belong in
`ros2_ws/src`; build them with `colcon build --symlink-install` from
`/workspace/ros2_ws`. The entrypoint sources that overlay when it exists.
Runtime settings, ROS logs, GUI configuration, and X11 authorization live in
`.runtime/`, which is excluded from Git and image builds.

Stop the simulation with:

```bash
./scripts/sim.sh stop
```

## Graphics fallback

If the host has no compatible DRI device or Gazebo reports rendering errors:

```bash
./scripts/sim.sh stop
WIPRO_SOFTWARE_GL=1 ./scripts/sim.sh up
```

Software rendering is slower, but preserves the same robot and ROS interfaces.
Other operating systems and remote displays need their own GUI configuration;
the image alone does not automatically configure a display server.

## Expected messages in the empty baseline

MoveIt can report that no 3D sensor plugin is configured for OctoMap updates,
and RViz can report that `/recognize_objects` is unavailable. The baseline has
no perception stack yet. These optional sensing interfaces are not required for
the measured planning/execution check. The retail camera and detector use their
own ROS topics listed above.

## Concepts and upstream references

Read `docs/baseline-concepts.md` for the planning/control data flow, joint versus
Cartesian goals, simulation time, and an interview explanation. Read
`docs/retail-cell-concepts.md` for shared scene geometry, IK, collision checking,
and the original commissioning sequence. See `docs/perception-concepts.md` for
camera calibration, the training method, and the perception-to-motion link.
See `docs/interview-guide.md` for design decisions, failure handling, and the
scope of the measurements.

- [UR Gazebo simulation](https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation/tree/jazzy)
- [UR ROS 2 driver and MoveIt configuration](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/jazzy)
- [UR simulation documentation](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_simulation_gz/ur_simulation_gz/doc/index.html)
- [ROS/Gazebo version compatibility](https://gazebosim.org/docs/harmonic/ros_installation/)
- [Docker on Ubuntu](https://docs.docker.com/engine/install/ubuntu/)

