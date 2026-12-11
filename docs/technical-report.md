# UR5e vision-guided pick-and-place in simulation

**Wipro robotics assignment · Technical report · 11 December 2026**

## Overview

This project uses a UR5e to pick requested cartons from a retail shelf and place them in a tray. Orders arrive on the ROS 2 topic `/order`. The robot observes the shelf, locates the requested products, plans its movements, grips each carton with suction, and reports the result.

I built on the official Universal Robots simulation and MoveIt configuration. The project adds the shelf and tray, an RGB-D camera, a trained product detector, a suction plugin and the order executor.

The final tests completed nine transfers across three scenarios, including moved stock and consecutive orders. Maximum final carton-center error was 1.891 mm. The following sections explain the implementation, the choices behind it and the limits of those results.

[Demo video](../artifacts/demo/ur5e-demo.mp4) · [Recorded order results](../artifacts/orders/README.md) · [Docker review guide](container-review.md)

## 1. System design

The implementation follows the assignment's three phases: establish the robot and world, add perception, then integrate grasping and order execution.

| Package | Responsibility |
|---|---|
| `wipro_cell_bringup` | World generation, launch, motion requests, planning-scene updates and orders |
| `wipro_perception` | RGB-D processing, training, detection and 3D localization |
| `wipro_suction` | Cup description and Gazebo attachment/release plugin |

```mermaid
flowchart LR
    CAMERA["RGB-D camera"] --> VISION["Trained detector + depth + TF"]
    VISION --> ORDER["Order executor"]
    REQUEST["/order"] --> ORDER
    ORDER --> MOVEIT["MoveIt"]
    SCENE["Planning scene"] --> MOVEIT
    MOVEIT --> CONTROL["Trajectory controller"]
    CONTROL --> GAZEBO["Gazebo"]
    ORDER --> CUP["Suction plugin"]
    CUP --> GAZEBO
    ORDER --> SCENE
    ORDER --> STATUS["/order_status"]
```

Gazebo and MoveIt need separate representations of the cell. Gazebo simulates bodies, contact and cameras. MoveIt uses collision geometry to plan arm motion. The [shared configuration](../ros2_ws/src/wipro_cell_bringup/config/cell.yaml) supplies both, avoiding mismatched shelf dimensions or coordinate frames.

The official packages supply the arm description, controls, kinematics solver and planning framework. My additions connect those components into the requested task. In particular, the IK work consists of solver integration, tool geometry, seed selection and validation.

## 2. Phase 1: Robot and retail world

### Environment and control

The laptop runs Ubuntu 26.04, while Docker provides the assignment's Ubuntu 24.04 and ROS 2 Jazzy environment. ROS, Gazebo and MoveIt run inside the container. The host supplies Docker and the desktop display.

The [recorded environment](../artifacts/orders/runtime.json) uses Ubuntu 24.04.4, Gazebo Sim 8.15.0, MoveIt 2.12.4 and `ur_simulation_gz` 2.6.0. Perception runs on the CPU. Mesa software rendering is also supported.

The [launch file](../ros2_ws/src/wipro_cell_bringup/launch/cell.launch.py) composes the official `ur_sim_control.launch.py` and `ur_moveit.launch.py` with `ur_type:=ur5e`. A small [Xacro wrapper](../ros2_ws/src/wipro_cell_bringup/urdf/ur5e.urdf.xacro) adds the cup and names the robot `ur5e` to match the MoveIt semantic description.

MoveIt executes through `scaled_joint_trajectory_controller` and `gz_ros2_control`. The simulated joints publish feedback on `/joint_states`. Startup waits for the trajectory controller to be active, since joint feedback can arrive before motion commands are usable. This follows the [official UR simulation architecture](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_simulation_gz/ur_simulation_gz/doc/index.html).

### Cell layout and physics

The robot stands at the `world` origin. The shelf faces it along positive X, with its front at X = 0.50 m. Shelf surfaces are at Z = 0.32 m and 0.68 m. The receiving tray sits toward negative Y, with a deck at Z = 0.24 m and a rim at 0.29 m.

| Product | Dimensions XYZ, m | Mass | Initial shelf |
|---|---|---:|---|
| `cereal_box` | 0.08 × 0.12 × 0.18 | 0.20 kg | Lower |
| `tea_box` | 0.08 × 0.11 × 0.14 | 0.12 kg | Lower |
| `juice_carton` | 0.08 × 0.10 × 0.18 | 0.25 kg | Upper |

Cartons are dynamic bodies with uniform-box inertias, gravity and friction. They spawn 1 mm above their supports and settle naturally. The [world generator](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/scene.py) uses a 1 ms maximum physics step.

The initial planning scene contains 18 static objects and three cartons, including collision geometry for the camera fixtures. It is applied once. Later product updates belong to perception and the executor, so nominal poses cannot overwrite a grasp or placement.

## 3. Phase 2: Camera and perception

### Camera choice and geometry

I chose a fixed RGB-D camera because color identifies the product and aligned depth supplies metric position. A fixed mount sees both shelf levels from one calibration and keeps the camera transform constant. Each order starts at the observation posture. Between items, the robot observes from the tray-clear pose and moves directly to the next pickup.

The camera is at XYZ = `[-0.30, 0.76, 0.78]` m, with roll/pitch/yaw `[0, 0.16, -0.70]` rad. It produces 640 × 480 images at 10 Hz in simulation time, with a 0.9 rad horizontal field of view. The depth stream is `32FC1` in metres.

The first camera position allowed the arm to obscure cereal. Comparing RGB, projected reference pixels and depth exposed that problem. Moving the mount sideways gave a usable view of all three front faces.

![Camera geometry check](../artifacts/perception/camera-check.png)

*Reference face points used to check projection, depth and the world transform.*

Gazebo's camera looks along local X. ROS optical coordinates use X right, Y down and Z forward. Static TF connects `world → shelf_camera_link → shelf_camera_optical_frame`.

For pixel $(u,v)$ and axial depth $d$, reconstruction is

$$
\mathbf{p}_C=
\begin{bmatrix}
(u-c_x)d/f_x\\
(v-c_y)d/f_y\\
d
\end{bmatrix},
\qquad
\mathbf{p}_W=R_{WC}\mathbf{p}_C+\mathbf{t}_{WC}.
$$

The recorded intrinsics are `fx = fy = 662.4504`, `cx = 320` and `cy = 240`. Depth is optical Z, so it can be substituted directly into this pinhole equation.

The [RGB-D reader](../ros2_ws/src/wipro_perception/wipro_perception/rgbd.py) pairs color and depth by exact timestamp, checks their frame and dimensions against `CameraInfo`, and looks up TF at capture time. Intrinsics and mounting geometry are known simulation inputs. A separate depth/projection check validates their implementation.

### Training the detector

The model is an OpenCV random forest that classifies pixels as background, cereal, tea or juice. This suits three visually distinct cartons and trains quickly on a CPU.

The [collector](../ros2_ws/src/wipro_perception/wipro_perception/collect.py) generates randomized shelf layouts and labels visible pixels using depth and known carton volumes. Products change shelf, lateral position, depth and presence. There are 108 training, 24 validation and 36 test layouts, including one empty test scene.

Splitting by layout keeps pixels from the same image out of different splits. Training adds exposure and channel-gain variation. It uses 198,840 labeled samples, with dataset seed 419 and training seed 517. The [manifest](../artifacts/perception/dataset-manifest.json) records the layouts.

Each pixel has eight features: three normalized RGB ratios, three ratios from a 5 × 5 neighborhood, brightness and saturation. Coordinates are excluded to prevent learning fixed image locations. The [trained forest](../ros2_ws/src/wipro_perception/models/shelf_forest.xml.gz) has 36 trees, maximum depth 11 and minimum sample count 6. Fitting took 16.570 s.

A larger detector would need broader training data to justify its complexity. The present model is appropriate for this controlled scene, with its visual limits discussed in Section 8.

### Turning detections into grasp targets

The [detector](../ros2_ws/src/wipro_perception/wipro_perception/detector.py) projects depth into `world` and keeps points inside the shelf-opening volume. This removes out-of-workspace background. Robot links entering that volume can still interfere, so both the initial and tray-clear viewing poses need a clear shelf view.

Pixels need at least 0.65 forest vote agreement. A 3 × 3 morphological close and connected-component search form candidate regions, with at least 120 pixels. Known carton dimensions then help reject implausible faces.

For each region, the low-X surface represents the exposed front. The fit uses the 12th percentile of X, points within ±4 mm of that surface, and the 2nd/98th percentiles of Y and Z for robust bounds. Their midpoint gives the face center. Adding half the known carton depth along X gives the box center.

The node publishes `vision_msgs/Detection3DArray` on `/cell/detections`, including identity, center, dimensions, timestamp and score. The score measures tree agreement and is not a calibrated probability.

Translation is measured from the camera. Orientation comes from the explicit assumption that cartons stand upright and square to the shelf. Combining these gives the required 6D grasp pose. Arbitrary package rotation is not estimated.

Gazebo poses provide training labels and independent test measurements. Runtime pick targets come from camera detections. The suction plugin separately uses physical poses to validate attachment.

## 4. Inverse kinematics and motion planning

### Solver and tool targets

The project retains MoveIt's `KDLKinematicsPlugin` for `ur_manipulator`. This numerical solver is already integrated with the official robot model. [IK requests](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/motion.py) target `tool0` in `world`, enable collision checking and allow two seconds to solve.

Several joint configurations can reach the same pose. Shelf and tray seeds favor elbow-up configurations after an earlier branch brought the forearm close to the tray. The client also chooses the nearest equivalent revolute angles within the robot's hard and soft limits.

The cup extends 94 mm along positive tool Z. For shelf picking, quaternion `[0, √0.5, 0, √0.5]` points that axis along positive world X. The flange target accounts for the extension

$$
x_{\mathrm{tool}}=x_{\mathrm{face}}-0.094-g.
$$

The pregrasp gap is 105 mm and the seal gap is 8 mm. For a face at X = 0.600 m, the flange targets are therefore 0.401 m and 0.498 m.

### Planning and collision checking

Collision-aware IK validates an endpoint. MoveIt must still find a route from the measured current state.

OMPL's default RRTConnect handles longer transfers to pregrasp, above the tray and the final return home. Between picks it plans from the measured tray-clear pose directly to the next pregrasp. Cartesian interpolation handles approach, lift, shelf withdrawal, tray descent and clearance.

Cartesian steps are at most 8 mm, with collision checking and a 0.12 m/s tool-speed limit. Results require a success code and at least 99.9% completion. Joint-step checks reject discontinuities. Joint-space planning has bounded retries before execution.

The carried carton must also participate in collision checking. The [grasp-scene helper](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/grasp_scene.py) replaces its world object with an attached body on the cup, padded by 12 mm on every face. During initial lift, only contact between that carton and its supporting board is allowed. The previous collision matrix is restored before withdrawal.

OMPL's `longest_valid_segment_fraction` is 0.001 to check narrow fixture edges more closely. Commissioning adds sampled state-validity checks at a maximum 0.04-rad joint increment. These remain discrete checks of modeled obstacles.

After execution, the client checks the action result and measured joint convergence. Tool-pose moves also require measured FK within 9 mm and 0.04 rad of the target. The joint-space home return uses joint convergence. Return motion uses 0.10 velocity/acceleration scaling after a faster return exceeded the simulated controller's tracking limit. Timeouts request cancellation, including a callback for late-accepted goals. [MoveIt kinematics](https://moveit.picknik.ai/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html) and [OMPL configuration](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html) describe the underlying facilities.

## 5. Phase 3: Suction and placement

A suction cup suits the exposed flat carton faces and avoids needing finger clearance around shelf-supported stock. The [URDF cup](../ros2_ws/src/wipro_suction/urdf/cup.xacro) has adapter, stem and lip collision shapes, a 24 mm lip radius, mass and inertia. Its fixed mount is preserved as a separate Gazebo physics link.

The [C++ plugin](../ros2_ws/src/wipro_suction/src/suction_system.cpp) accepts attachment only when the cup is empty, the product exists, the tip is within −2 to +17 mm of the front plane, alignment is at least 0.985, and the complete lip fits inside the face.

It then creates a fixed detachable joint between cup and carton. Release removes that constraint and gravity settles the carton. Carton poses are never assigned during operational transport. This is idealized suction: the capture gap is a simulation tolerance, and pressure, compliance and slip are outside the model.

Commands and acknowledgements use `/cell/suction/command` and `/cell/suction/state`. UUID tokens match replies to requests. The client retries every 0.4 s for up to 5 s. The plugin caches its latest reply for immediate duplicate requests and rejects attachment/release while paused.

At grasp, measured tool FK and the detected box pose give the relative transform

$$
{}^{T}T_B=({}^{W}T_T)^{-1}{}^{W}T_B.
$$

For a desired release box pose, the tool target is

$$
{}^{W}T_{T,\mathrm{release}}
={}^{W}T_{B,\mathrm{release}}({}^{T}T_B)^{-1}.
$$

Keeping the full transform accounts for the actual tool pose at grasp.

The carton rises 32 mm before withdrawal. The upper-shelf lift also backs away 80 mm to avoid a difficult near-extension path. Withdrawal clears the carton back past the shelf front with 45 mm extra clearance.

Three tray slots are filled from the farther row first. Transfer ends 140 mm above release, followed by vertical descent. Release occurs 18 mm above the resting position. For tea, the shortest carton, this leaves the cup lip nominally 14 mm above the tray rim. MoveIt then records the expected resting carton as a world obstacle.

## 6. Order execution and failures

An order is JSON inside `std_msgs/String`

```json
{"order_id": "demo-001", "items": ["cereal_box", "tea_box", "juice_carton"]}
```

This is easy to submit through the ROS CLI. A typed action would be a better interface if the task grows to require cancellation or richer feedback.

The [executor](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/order_node.py) validates products, duplicate entries, tray capacity and cell state. It allows one active order, remembers accepted IDs to reject replay, and tracks placed products across orders. The cell stocks one instance of each SKU.

Readiness requires the initial planning scene, measured joints, active controller, empty-cup acknowledgement and a fresh detection message. It is an initialization/fault flag, rather than a continuous health monitor.

At each observation, the node waits for a new world-frame message, no more than 900 ms old, with finite product positions and sufficient score. It checks all requested stock from home before starting. After each placement, it acquires the next product from the tray-clear pose, avoiding an intermediate home detour.

The sequence is

```text
observe → pregrasp → approach → suction_on → lift → retreat
        → transfer → lower → suction_off → clear_tray
        → observe next item, or return home after the final item
```

A simple sequential executor keeps this fixed workflow readable. More recovery branches would justify a state-machine or behavior-tree framework.

`/order_status` reports phases and outcomes. Invalid or overlapping orders are rejected. Fresh observations with missing stock produce `stopped`. Missing sensing, motion, seal or scene failures produce `failed` and latch a fault, preserving the latest acknowledged grasp state. Completion follows the final placement, tray clearance and return home.

A full `./scripts/sim.sh up` restart resets physics, planning scene, inventory and tray state together. Gazebo's GUI reset alone leaves ROS task state inconsistent.

## 7. Verification and results

Checks were added in stages: known-pose robot motion, camera geometry, learned detection, camera-guided approach and complete orders.

The camera-equipped commissioning test checks 21 world objects, rejects a deliberately colliding goal and executes four approaches plus return. Maximum approach-position error is 1.679 mm. The [camera geometry check](../artifacts/perception/camera-check.json) has a maximum reconstruction error of 1.105 mm.

### Perception

The [training report](../artifacts/perception/training-report.json) matches correct-class predictions to reference 2D boxes at IoU ≥ 0.5. Localization error is measured against known front-face centers.

| Metric | Validation | Held-out test |
|---|---:|---:|
| Layouts / product instances | 24 / 55 | 36 / 72 |
| True positives / false positives / false negatives | 55 / 0 / 0 | 72 / 0 / 0 |
| Mean matched box IoU | 0.9947 | 0.9942 |
| Median front-center error | 2.334 mm | 2.212 mm |
| 95th-percentile error | 2.727 mm | 2.803 mm |
| Maximum error | 2.803 mm | 2.893 mm |
| Median processing time | 310.3 ms | 306.7 ms |

Processing time implies roughly three inferences per second on the tested CPU. The task uses stationary observations, so camera rate and detector throughput need not match.

The [live check](../artifacts/perception/live-check.json) follows rearranged stock and excludes removed juice. An earlier [camera-guided approach](../artifacts/perception/vision-approach.json) reaches its 170 mm flange standoff within 2.061 mm.

### Complete orders

The [order verifier](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/check_orders.py) sends real ROS orders, inspects MoveIt attachments and independently reads Gazebo poses. Expected tray positions come from slot geometry and carton height.

| Scenario | Sequence | Sim / wall time | Largest placement error |
|---|---|---:|---:|
| [Nominal](../artifacts/orders/nominal.json) | Cereal, tea, juice | 73.388 / 74.079 s | 1.886 mm |
| [Shifted](../artifacts/orders/shifted.json) | Tea, juice, cereal | 77.907 / 78.304 s | 1.891 mm |
| [Consecutive orders](../artifacts/orders/split.json) | Juice, then cereal and tea | 81.058 / 81.146 s | 1.885 mm |

Times cover successful order execution and exclude startup and preceding negative checks. Tea moves approximately 52.5 mm from its nominal XY position in the shifted test.

Each order has exactly one return-home phase, after its last placement. All nine transfers show the padded MoveIt attachment, removal of its world duplicate and restored support-collision policy. Measured lift is 31.939–32.010 mm. Cartons finish upright, with zero drift between the two post-release samples and no remaining attachment.

Placement acceptance limits are 20 mm center error, 5 mm vertical error, 0.09 rad rotation and 2 mm drift. The verifier also checks that reported and MoveIt tray positions agree with independently calculated slots.

Negative tests cover missing stock, unknown/duplicate products, busy orders, replay, previously placed products, distant suction and paused actuation. Seven unit regressions cover [order sequencing and failures](../ros2_ws/src/wipro_cell_bringup/test/test_order_failures.py) and [Gazebo pose parsing](../ros2_ws/src/wipro_cell_bringup/test/test_simulator_feedback.py).

The [demo video](../artifacts/demo/ur5e-demo.mp4) shows a nominal order at actual speed. Its camera inset is labeled as a validation frame.

## 8. Lessons and remaining limits

Several failures shaped the final design. Camera occlusion required a different mount. An unfavorable IK branch required better seeds. A close shelf graze led to carried-object padding. Padding then required a narrow support-contact exception. Low tray release risked lip/rim contact, which led to the 18 mm release height.

The main lesson was to verify each handoff: image to world coordinates, IK to executable path, physical grasp to planning-scene attachment, and commanded placement to measured resting pose.

The results apply to three distinct simulated cartons, known dimensions, upright orientation and a static shelf. The held-out set shares that environment and includes only one empty layout. Broader appearance, rotation and occlusion tests are needed before claiming general perception performance.

Suction is a rigid constraint, collision checks are discretized, and the executor stores expected tray occupancy. Independent physical placement measurement currently belongs to the verifier. Practical extensions are rotated-object estimation, runtime grasp/placement sensing, broader obstacle perception and controlled recovery after faults.

## 9. Reproducing the work

Use an x86-64 Linux desktop with Docker Engine, Compose, X11/XWayland and `xauth`. From the repository root

```bash
./scripts/sim.sh build
./scripts/sim.sh up
./scripts/sim.sh exec ros2 topic echo /order_status
```

Use the [README](../README.md) for readiness and order commands. Reproduce the current direct-transfer checks from source. The [Docker guide](container-review.md) covers the separately versioned prebuilt image.

Each order test needs fresh stock

```bash
./scripts/sim.sh up
./scripts/sim.sh check-orders nominal
./scripts/sim.sh up
./scripts/sim.sh check-orders shifted
./scripts/sim.sh up
./scripts/sim.sh check-orders split
```

For component checks, use `check-cell`, `check-camera`, `check-perception` and `check-vision-motion --item cereal_box` through the same script. Run them separately from orders.

To regenerate training evidence

```bash
./scripts/sim.sh collect-data
./scripts/sim.sh train-detector
cp .runtime/perception-data/manifest.json artifacts/perception/dataset-manifest.json
./scripts/sim.sh up
```

The copy keeps the checked-in manifest consistent with the model's recorded hash. The [Dockerfile](../Dockerfile) pins the base image; installed package versions and the published image snapshot identify the tested environment.
