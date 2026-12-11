# UR5e vision-guided pick-and-place

A simulated retail robot for the Wipro robotics assignment. Send a product list
on `/order`; the UR5e finds the cartons with an RGB-D camera, picks them from a
shelf, and places them in a tray. The project uses the official UR robot and
control packages, MoveIt for planning, and Gazebo for physics and sensors.

- [Demo video](https://drive.google.com/file/d/1GEtI1YhjSE7MqgdCPr-RhV_B_6w58Wuz/view?usp=sharing)
- [Technical report](docs/technical-report.md)
- [Order verification and measured results](artifacts/orders/README.md)
- [Run the published Docker image](docs/container-review.md) without building the source

## Start the cell

Use an x86-64 Linux desktop with Docker Engine, Docker Compose, X11 or XWayland,
and `xauth`. The container supplies Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic,
and MoveIt 2. The host supplies the display and graphics devices.

On an Ubuntu host without Docker, run this once from your desktop terminal:

```bash
bash scripts/install-docker.sh
```

From the repository root, start the cell:

```bash
./scripts/sim.sh up
./scripts/sim.sh focus
```

`up` builds the image and ROS packages, then recreates the simulation container.
Gazebo and RViz open on the desktop. The repository is mounted at `/workspace`,
so source changes survive container restarts. The launcher copies the current
X11 authorization cookie and runs with your user ID to preserve file ownership.

Follow progress in one terminal:

```bash
./scripts/sim.sh exec ros2 topic echo /order_status
```

In a second terminal, wait for `data: true`, then send an order:

```bash
./scripts/sim.sh exec ros2 topic echo /cell/orders_ready std_msgs/msg/Bool \
  --qos-durability transient_local --filter 'm.data' --once --timeout 60
./scripts/sim.sh exec ros2 topic pub --once /order std_msgs/msg/String \
  '{data: "{\"order_id\":\"demo-001\",\"items\":[\"cereal_box\",\"tea_box\",\"juice_carton\"]}"}'
```

A successful order ends with `{"event":"completed",...}` after the robot
clears the tray and returns to its observation posture. Between items, it
observes from the tray-clear pose and plans directly to the next pickup.
Run `./scripts/sim.sh up`
to restock and reset the cell. This resets Gazebo, MoveIt, and order bookkeeping
together; use it instead of Gazebo's GUI reset.

## Orders and feedback

| Topic | Message and purpose |
|---|---|
| `/order` | `std_msgs/String` containing JSON with an `items` array of product IDs. The optional `order_id` links feedback to the request; the node generates one if omitted. |
| `/order_status` | JSON in `std_msgs/String`: acceptance, task phases, detections, placements, and the final result. |
| `/cell/orders_ready` | Latched `std_msgs/Bool`. Published after startup checks for the scene, active controller, suction connection, and a recent detector frame. Faults clear it. |
| `/cell/suction/command`, `/cell/suction/state` | Token-matched commands and acknowledgments bridged to Gazebo. The order executor controls the cup during a run. |

The product IDs are `cereal_box`, `tea_box`, and `juice_carton`. The executor
checks visibility before starting and observes each product again before picking.
It rejects unknown or duplicate products, previously accepted order IDs, already
placed items, and orders submitted while busy. Missing stock ends the order with
`stopped`. A stale camera stream or a motion, seal, or scene error produces
`failed`, with the current phase and latest acknowledged gripper state.

A motion timeout requests action cancellation when a goal handle is available.
After a fault, restart with `./scripts/sim.sh up` to restore the arm, shelf, tray,
and accepted order IDs together.

## Check the complete task

Each scenario needs a fresh cell because it moves the robot and consumes stock:

```bash
./scripts/sim.sh up
./scripts/sim.sh check-orders nominal
./scripts/sim.sh up
./scripts/sim.sh check-orders shifted
./scripts/sim.sh up
./scripts/sim.sh check-orders split
```

All three check attachment in MoveIt, physical lift and transport in Gazebo,
release, and the settled tray pose. `shifted` moves tea and changes the picking
order. `split` sends one product followed by a second order for two more, checking
that tray occupancy persists. The checks also exercise invalid requests, busy
orders, replayed IDs, missing stock, and rejected suction commands.

Records are saved in [artifacts/orders](artifacts/orders/README.md). Run the
failure-handling unit tests without moving the arm:

```bash
./scripts/sim.sh exec python3 -m unittest discover \
  -s /workspace/ros2_ws/src/wipro_cell_bringup/test
```

## Find your way around the source

| Location | What to read there |
|---|---|
| [cell.launch.py](ros2_ws/src/wipro_cell_bringup/launch/cell.launch.py) | Composes the official UR simulation and MoveIt launches with the cell, camera, and task nodes. |
| [cell.yaml](ros2_ws/src/wipro_cell_bringup/config/cell.yaml) | Shared fixture geometry, products, camera pose, motion settings, and tray slots. Values use metres, kilograms, and radians. |
| [order_node.py](ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/order_node.py) | Validates orders and sequences observation, picking, placement, and feedback. Start with `run`, `pick`, and `place`. |
| [motion.py](ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/motion.py) | IK, planning, Cartesian segments, execution, and measured joint feedback. |
| [grasp_scene.py](ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/grasp_scene.py) | Moves cartons between world and attached collision states. |
| [wipro_perception](ros2_ws/src/wipro_perception/wipro_perception/) | RGB-D synchronization, projection, trained detection, data collection, and evaluation. |
| [suction_system.cpp](ros2_ws/src/wipro_suction/src/suction_system.cpp) | Checks the cup seal and creates or removes the Gazebo grasp constraint. |
| [sim.sh](scripts/sim.sh) | Entry point for building, running, checking, and inspecting the project. |

The [interview guide](docs/interview-guide.md) connects these files to the
design decisions.

## Camera and detector

The fixed camera publishes aligned 640 × 480 RGB and axial depth. A trained
OpenCV random forest identifies the three product appearances. Depth,
`CameraInfo`, and TF place each front face in `world`. Cartons are assumed to be
upright and aligned with the shelf; the detector measures translation.

| Topic | Data |
|---|---|
| `/cell/camera/rgb/image_raw` | Color image |
| `/cell/camera/depth/image_raw` | `32FC1` depth in metres |
| `/cell/camera/camera_info` | Pinhole intrinsics |
| `/cell/detections` | Time-stamped `vision_msgs/Detection3DArray` in `world` |
| `/cell/camera/detections_overlay` | Labeled image for a viewer |
| `/cell/perception_markers` | Estimated front-face centers for RViz |

The trained model is included in `ros2_ws/src/wipro_perception/models/` and loads
automatically. To repeat data collection and training:

```bash
./scripts/sim.sh collect-data
./scripts/sim.sh train-detector
./scripts/sim.sh up
./scripts/sim.sh check-perception
```

Collection moves the cartons to generate labeled layouts. It saves RGB, depth,
and masks in `.runtime/perception-data/`. Simulator truth supplies training labels
and evaluation measurements. The runtime detector uses camera messages, TF, and
known carton sizes. See [perception concepts](docs/perception-concepts.md) for
projection, features, and evaluation.

## Check individual stages

Run these while no order or other check is active. Start from a fresh cell at
its default layout and observation posture:

```bash
./scripts/sim.sh check-cell
./scripts/sim.sh check-camera
./scripts/sim.sh check-perception
./scripts/sim.sh check-vision-motion --item cereal_box
```

`check-cell` compares the collision scene with the shared configuration, rejects
a shelf-intersecting goal, and executes four known tool approaches. It samples
returned and interpolated joint states for collisions at increments of at most
0.04 rad. This is a discrete check of the configured geometry.

`check-camera` checks projection against known face points. `check-perception`
moves and removes products, checks detections, then restores the layout.
`check-vision-motion` uses a fresh detection for a 17 cm `tool0` standoff approach and
return. These isolate faults before testing the complete pick-and-place sequence.
Records are in [artifacts/cell](artifacts/cell/README.md) and
[artifacts/perception](artifacts/perception/README.md).

The earlier empty-world control check remains available:

```bash
WIPRO_SCENE=baseline ./scripts/sim.sh up
./scripts/sim.sh check
./scripts/sim.sh versions
```

It executes an outward motion and return at 15% scaling and checks measured joint
feedback. Its targets are intended for the empty world. See
[baseline concepts](docs/baseline-concepts.md) and the
[recorded baseline](artifacts/baseline/README.md).

## Work inside the container

```bash
./scripts/sim.sh shell
./scripts/sim.sh exec ros2 node list
./scripts/sim.sh exec ros2 control list_controllers
./scripts/sim.sh logs -f
./scripts/sim.sh status
./scripts/sim.sh stop
```

`Ctrl+C` in the log viewer leaves the simulation running. Build source edits from
`/workspace/ros2_ws` with `colcon build --symlink-install`, or use `sim.sh up` to
build and restart. The entrypoint sources the ROS overlay. Logs, display cookies,
and generated SDF live in the ignored `.runtime/` directory.

For Python formatting, install Black 25.1.0 and use the settings in `pyproject.toml`:

```bash
python3 -m black ros2_ws/src scripts/check_motion.py
```

If graphics fail, enable software rendering:

```bash
./scripts/sim.sh stop
WIPRO_SOFTWARE_GL=1 ./scripts/sim.sh up
```

This is slower and still needs a host display server. The published image uses
software rendering by default. The ROS base image is pinned by digest; APT
package versions are recorded in the image, and a rebuild may resolve newer
packages. Reuse a published revision tag when comparing the same environment.

## Read more

- [Cell geometry, IK, and collision handling](docs/retail-cell-concepts.md)
- [Camera geometry and learned perception](docs/perception-concepts.md)
- [Design decisions and interview preparation](docs/interview-guide.md)
- [Official UR Gazebo simulation](https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation/tree/jazzy)
- [Official UR driver and MoveIt configuration](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/jazzy)
- [ROS/Gazebo compatibility](https://gazebosim.org/docs/harmonic/ros_installation/)
