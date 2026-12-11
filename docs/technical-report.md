# UR5e vision-guided pick-and-place in simulation

**Technical report for the Wipro robotics assignment**

**Date:** 11 December 2026

**Implementation:** ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, RGB-D perception and a simulated suction end-effector

## Abstract

This project implements a request-driven retail picking cell. An official Universal Robots UR5e model retrieves three types of carton from a two-level shelf and places them in a receiving tray. A ROS 2 node accepts a list of product identifiers on `/order`, obtains camera-derived product positions, plans collision-checked arm motion, actuates a suction end-effector, and publishes progress and terminal status.

The work builds on the official robot description, simulation integration, controllers and MoveIt configuration. The project adds the retail world, a fixed RGB-D camera, a trained OpenCV random-forest segmentation model, depth-based carton localization, a Gazebo suction plugin, and the order executor. Runtime product translation comes from synchronized camera observations. Known package dimensions and an upright, axis-aligned stock arrangement supply the remaining geometric assumptions.

The held-out perception test contains 36 layouts with 72 product instances. It records 72 true positives, zero false positives and zero false negatives at a 2D bounding-box IoU threshold of 0.5. Median front-face localization error is 2.212 mm, with a maximum of 2.893 mm. Three final order scenarios complete nine physical transfers, including rearranged stock and two consecutive orders without restocking. The largest final carton-center error is 1.891 mm. These measurements establish operation in the configured simulated cell. They do not establish performance on real packaging, arbitrary object orientations, or a statistically large range of environments.

The [demonstration video](../artifacts/demo/ur5e-demo.mp4), [order evidence](../artifacts/orders/README.md), and [published-container instructions](container-review.md) accompany this report. Numerical results below link to their machine-readable records.

## Contents

1. [Assignment objectives and implementation scope](#1-assignment-objectives-and-implementation-scope)
2. [Architecture and ROS interfaces](#2-architecture-and-ros-interfaces)
3. [Runtime environment and official UR integration](#3-runtime-environment-and-official-ur-integration)
4. [Phase 1 — Retail cell and physical scene](#4-phase-1--retail-cell-and-physical-scene)
5. [Phase 2 — Camera and trained perception](#5-phase-2--camera-and-trained-perception)
6. [Inverse kinematics and collision-aware motion](#6-inverse-kinematics-and-collision-aware-motion)
7. [Phase 3 — Suction integration and object transfer](#7-phase-3--suction-integration-and-object-transfer)
8. [Order orchestration and failure handling](#8-order-orchestration-and-failure-handling)
9. [Verification method and measured results](#9-verification-method-and-measured-results)
10. [Problems encountered and engineering changes](#10-problems-encountered-and-engineering-changes)
11. [Limitations and extensions](#11-limitations-and-extensions)
12. [Reproduction procedure](#12-reproduction-procedure)
13. [Implementation map and references](#13-implementation-map-and-references)

## 1. Assignment objectives and implementation scope

The brief asks for three deliverables, comprising a codebase, a simulation video and a report explaining how the task was achieved. Its three implementation phases are used as the organizing structure here. The evaluation also gives substantial weight to architecture, simulation quality and reproducibility.

| Evaluation area in the brief | Points | Implemented work and evidence |
|---|---:|---|
| UR5e, shelf, MoveIt and launch files | 25 | Official UR packages composed by a project launch, a shared shelf/world configuration, and autonomous pose-goal commissioning |
| Camera integration and model creation | 15 | Fixed RGB-D sensor, synchronized ROS stream, coordinate transformations, generated training data, trained forest and held-out evaluation |
| Orchestration | 10 | `/order` subscriber, sequential task phases, freshness checks, inventory and tray state, correlated status and bounded failure handling |
| Gripper integration | 10 | URDF-mounted suction cup, ROS actuation bridge, geometric seal checks and a physics-engine grasp constraint |
| Design and architecture | 10 | Three ROS packages with separate responsibilities and explicit interfaces |
| Gazebo simulation | 20 | Dynamic cartons, mass/inertia, gravity, contact, shelf supports, receiving tray and camera fixtures |
| Code quality, documentation and reproducibility | 10 | Container environment, source and model artifacts, verification tools, demo and technical documentation |

This table maps the implementation to the rubric. It makes no prediction about the score.

The cell stocks one instance of each of `cereal_box`, `tea_box` and `juice_carton`. Orders may name one or more distinct stocked products. The tray has three configured slots. A previously placed product is retained in the inventory state and cannot be ordered again until the cell is restarted. Multiple instances of the same SKU, arbitrary quantities and continuous replenishment are outside the current task model.

The distinction between upstream and project work is explicit. Universal Robots supplies the arm meshes, joint structure, inertial data, simulation control integration and MoveIt robot configuration. MoveIt supplies kinematics services, motion planning, collision checking and trajectory execution. The project develops the scene, camera integration and learned detector, grasp geometry, suction plugin, task sequencing, scene-state updates, verification and packaging. In particular, the IK contribution is the selection, integration, seeding and validation of the supplied solver.

## 2. Architecture and ROS interfaces

### 2.1 Package responsibilities and data flow

| Package | Responsibility | Main implementation |
|---|---|---|
| `wipro_cell_bringup` | Generate the scene, launch the stack, manage MoveIt objects and execute orders | [launch](../ros2_ws/src/wipro_cell_bringup/launch/cell.launch.py), [order node](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/order_node.py) |
| `wipro_perception` | Read RGB-D frames, train and run the classifier, fit carton faces and publish detections | [detector](../ros2_ws/src/wipro_perception/wipro_perception/detector.py), [ROS node](../ros2_ws/src/wipro_perception/wipro_perception/node.py) |
| `wipro_suction` | Describe the cup and implement its simulated actuation | [cup Xacro](../ros2_ws/src/wipro_suction/urdf/cup.xacro), [C++ system plugin](../ros2_ws/src/wipro_suction/src/suction_system.cpp) |

```mermaid
flowchart TD
    CONFIG["Shared cell configuration"] --> WORLD["Gazebo world and dynamic cartons"]
    CONFIG --> SCENE["MoveIt planning scene"]
    WORLD --> CAMERA["RGB-D sensor"]
    CAMERA --> BRIDGE["Gazebo to ROS bridge"]
    BRIDGE --> DETECTOR["Synchronized RGB-D and trained detector"]
    DETECTOR --> DETECTIONS["Detection3DArray in world frame"]
    ORDER["ROS order topic"] --> EXECUTOR["Order executor"]
    DETECTIONS --> EXECUTOR
    EXECUTOR --> MOVEIT["MoveIt IK and motion planning"]
    SCENE --> MOVEIT
    MOVEIT --> CONTROL["Trajectory controller and gz_ros2_control"]
    CONTROL --> WORLD
    EXECUTOR --> SUCTION["Token-matched suction command"]
    SUCTION --> PLUGIN["Gazebo suction constraint"]
    PLUGIN --> WORLD
    PLUGIN --> ACK["Suction acknowledgement"]
    ACK --> EXECUTOR
    EXECUTOR --> SCENE
    EXECUTOR --> STATUS["Order status"]
```

Two representations of the scene are necessary. Gazebo represents physical bodies, contacts and sensor rendering. MoveIt represents the robot and obstacles used by the planner. A carton grasped in Gazebo must also become an attached collision body in MoveIt. Otherwise a visually correct grasp can still produce a path that drives the carried carton through a shelf.

The shared YAML configuration prevents separate hand-maintained definitions of fixed geometry. Runtime updates then move product representations through the states observed on the shelf, attached to the cup, and placed in the tray.

### 2.2 Interface contracts

| ROS interface | Type | Meaning |
|---|---|---|
| `/order` | `std_msgs/msg/String` | JSON containing an optional `order_id` and a nonempty `items` array |
| `/order_status` | `std_msgs/msg/String` | JSON events with order ID, simulation time, phase and relevant result or reason |
| `/cell/orders_ready` | `std_msgs/msg/Bool`, transient local | Initial readiness and fault latch for order acceptance |
| `/cell/scene_ready` | `std_msgs/msg/Bool`, transient local | Initial planning scene has been applied |
| `/cell/camera/rgb/image_raw` | `sensor_msgs/msg/Image` | Pixel-aligned color image |
| `/cell/camera/depth/image_raw` | `sensor_msgs/msg/Image` | Axial depth, in metres for the active `32FC1` stream |
| `/cell/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Pinhole intrinsics and image dimensions |
| `/cell/detections` | `vision_msgs/msg/Detection3DArray` | Product IDs, scores, world-frame box-center poses and dimensions |
| `/cell/camera/detections_overlay` | `sensor_msgs/msg/Image` | Inspection image with predictions |
| `/cell/perception_markers` | `visualization_msgs/msg/MarkerArray` | Front-face markers in RViz |
| `/cell/suction/command` and `/cell/suction/state` | `std_msgs/msg/String` | Correlated gripper request and response |

MoveIt integration uses `/compute_ik`, `/compute_fk`, `/plan_kinematic_path`, `/compute_cartesian_path`, `/check_state_validity`, `/apply_planning_scene`, `/get_planning_scene` and the `/execute_trajectory` action.

The brief permits a chosen order message type. JSON inside `std_msgs/String` makes manual review possible with the ROS CLI and avoids adding an interface package for this small command set. The tradeoff is runtime schema checking and weaker tooling than a typed custom message or action. A production order interface should use typed fields and an action if cancellation and long-running feedback are required.

### 2.3 Separation of operational and verification information

The operational detector obtains product location from RGB, depth, intrinsics and TF. The executor uses those detections for grasp targets. Configured SKU dimensions and the fixed scene are prior knowledge.

Gazebo product poses are used by the dataset collector to label synthetic training examples, by verification tools to measure error, and by the suction plugin to validate a physical seal. The order node does not use Gazebo product poses as its picking targets. This separation lets the shifted-stock test evaluate whether the robot follows the camera observation.

## 3. Runtime environment and official UR integration

### 3.1 Containerized software environment

The development laptop runs Ubuntu 26.04. The assignment's Ubuntu 24.04 and ROS 2 Jazzy environment runs inside Docker. ROS, MoveIt, Gazebo, the model and the project nodes execute inside the container. The host provides the Linux kernel, Docker daemon and desktop display. The source directory is bind-mounted during development.

| Component | Recorded final-order environment |
|---|---|
| Container OS | Ubuntu 24.04.4 |
| ROS distribution | Jazzy |
| Gazebo Sim | 8.15.0, Harmonic family |
| MoveIt | 2.12.4 |
| `ur_simulation_gz` | 2.6.0 |
| OpenCV used for training | 4.6.0 |
| Compute assumption | CPU execution, no discrete GPU required |

Versions come from [order runtime metadata](../artifacts/orders/runtime.json) and [training metadata](../ros2_ws/src/wipro_perception/models/shelf_forest.json). Earlier commissioning stages also retain their package-version snapshots under `artifacts/baseline` and `artifacts/cell`.

The [Dockerfile](../Dockerfile) pins the ROS base image by digest. ROS and Ubuntu packages installed by APT can change across future builds, so a base digest alone does not freeze every dependency. Package-version records document the tested environment, while the published review-image digest identifies the packaged artifact exactly. The review stage contains installed packages, source and the trained model. It uses a normal `colcon build` so installed files remain usable after build directories are removed.

X11/XWayland authorization is supplied through a display cookie. The scripts use the host user's UID/GID for development files. Mesa software rendering is available, including in the review launcher, and lets reviewers run the GUI without a discrete GPU. Display support remains a host integration requirement.

### 3.2 Robot description, launch and control chain

The project launch composes the official `ur_sim_control.launch.py` and `ur_moveit.launch.py` with `ur_type:=ur5e`. The [URDF wrapper](../ros2_ws/src/wipro_cell_bringup/urdf/ur5e.urdf.xacro) includes the official Gazebo-capable robot description and adds the cup. Its robot name is `ur5e` to match the released MoveIt SRDF. Gazebo's model entity is named `ur`, which the suction system uses to find the cup link.

The execution chain is

```text
MoveIt ExecuteTrajectory
  -> scaled_joint_trajectory_controller
  -> gz_ros2_control / GazeboSimSystem
  -> simulated UR5e joints
  -> joint_state_broadcaster
  -> /joint_states
```

The task waits for measured joints and an active trajectory controller before operating. An action server's existence alone does not establish that its controller is ready to execute.

This arrangement preserves the official robot and control stack while allowing project-specific tooling through Xacro and launch composition. The simulation uses Gazebo's hardware interface. The official real-robot driver package is available in the environment, but no physical UR controller is connected. The upstream simulation architecture is documented by [Universal Robots](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_simulation_gz/ur_simulation_gz/doc/index.html).

## 4. Phase 1 — Retail cell and physical scene

### 4.1 Geometry, reach and stock

All scene values use metres, kilograms and radians in `world`. The shelf lies in positive world X, with its opening facing the robot. The robot base is at the world origin. The receiving tray lies toward negative Y. This separates the picking and depositing regions while allowing the arm to turn between them.

The [shared scene configuration](../ros2_ws/src/wipro_cell_bringup/config/cell.yaml) defines the following important dimensions.

| Quantity | Value |
|---|---|
| Shelf front plane | X = 0.50 m |
| Shelf depth and usable board width | 0.40 m and 0.80 m |
| Lower and upper support surfaces | Z = 0.32 m and 0.68 m |
| Back-panel center | X = 0.90 m |
| Tray deck dimensions | 0.38 × 0.32 m |
| Tray deck top and rim top | Z = 0.24 m and 0.29 m |
| Tray slot centers, XY | (0.10, −0.68), (0.10, −0.52), (−0.085, −0.60) m |

| Product | Dimensions XYZ, m | Mass, kg | Nominal center XYZ, m |
|---|---|---:|---|
| `cereal_box` | 0.08 × 0.12 × 0.18 | 0.20 | (0.64, −0.21, 0.41) |
| `tea_box` | 0.08 × 0.11 × 0.14 | 0.12 | (0.64, 0.20, 0.39) |
| `juice_carton` | 0.08 × 0.10 × 0.18 | 0.25 | (0.64, 0.00, 0.77) |

These sizes create broad, planar front faces for suction. Product colors and decorative bands provide distinct simulated appearances. The visual details do not add extra contact bodies. The cell is deliberately constrained enough for a CPU perception pipeline while still requiring shelf clearance, upper-shelf reach, collision-aware transfer and tray placement.

The two far-row tray centers are 160 mm apart along Y. With the largest carton width of 120 mm, their nominal surface separation is 40 mm. Filling that row before the nearer slot preserves approach room. Slot selection follows retained tray occupancy across orders.

### 4.2 Physical modeling and scene consistency

The [world generator](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/scene.py) builds the shelf, floor, tray and camera fixtures as static bodies. Cartons are dynamic rigid bodies. It computes uniform-box inertias

$$
I_{xx}=\frac{m}{12}(s_y^2+s_z^2),\qquad
I_{yy}=\frac{m}{12}(s_x^2+s_z^2),\qquad
I_{zz}=\frac{m}{12}(s_x^2+s_y^2).
$$

The simulation uses gravity of −9.81 m/s², a 1 ms maximum physics step and configured contact friction of 0.8. Cartons spawn 1 mm above their support and settle under gravity. The tray has a physical deck, rims and legs.

The camera-equipped initial MoveIt scene contains 21 world collision objects, comprising 18 static boxes and three products. The earlier pre-camera commissioning record contains 19 objects. The count increased when the stand and camera housing were added to both scene representations.

The [scene publisher](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/scene_publisher.py) applies the initial world once and publishes latched readiness after acceptance. Continually reapplying nominal product poses would overwrite perception and grasp updates. During operation, detections refresh visible, unplaced products. Attached and placed products are managed by the task executor.

### 4.3 Commissioning before perception

The commissioning sequence first verifies the robot and fixed scene independently of the learned detector. It checks configured collision objects, shelf support heights, a deliberately shelf-intersecting goal, four 6D standoff poses and return motion. Returned paths are additionally sampled with a maximum 0.04-rad joint increment and checked through MoveIt's state-validity service.

This staged test helps isolate failures. If a known reachable standoff cannot be executed, the issue lies in description, controller, transforms, IK, scene or planning configuration. Camera-derived targets are introduced only after this foundation is working. The numerical results are distinguished from later perception and full-order tests in Section 9.

## 5. Phase 2 — Camera and trained perception

### 5.1 Sensor choice and mounting rationale

The cell uses a fixed RGB-D camera. RGB supports product classification, while depth provides metric translation. A single RGB image with a known box model could support pose fitting, but depth gives a direct and inspectable route from a classified surface pixel to a 3D point.

A fixed camera keeps the world-to-camera transform constant and provides a common view of both shelf levels. It also allows the robot to return to an observation posture before each pick. An eye-in-hand camera would offer closer inspection and active viewpoints, at the cost of arm-dependent transforms, hand-eye calibration and more motion to acquire observations.

The configured camera-link pose is `[-0.30, 0.76, 0.78, 0.0, 0.16, -0.70]` in XYZ/RPY. The side-offset mount was selected after checking visibility of all three front faces. A poorly placed view allowed robot or shelf geometry to obscure important depth samples. The final camera pose, stand and housing are represented in the scene.

| Sensor property | Setting |
|---|---|
| Resolution | 640 × 480 |
| Horizontal field of view | 0.9 rad, approximately 51.6° |
| Requested update rate | 10 Hz in simulation time |
| Near/far clip | 0.12 m / 3.0 m |
| Depth encoding in the running cell | `32FC1`, metres |
| Depth interpretation | Distance along optical Z |
| Intrinsics in recorded camera check | `fx = fy = 662.4504`, `cx = 320`, `cy = 240` |

![Camera projection and depth validation](../artifacts/perception/camera-check.png)

*Camera commissioning evidence. The check compares projected reference face points with measured depth before evaluating the learned detector.*

### 5.2 Frames, synchronization and projection

Gazebo's camera link looks along its local positive X axis. ROS optical coordinates use X right, Y down and Z forward. A fixed transform with roll −π/2 and yaw −π/2 supplies the optical frame

```text
world
  -> shelf_camera_link
  -> shelf_camera_optical_frame
```

The bridge supplies the same optical-frame identifier for color, depth and `CameraInfo`. [RgbdStream](../ros2_ws/src/wipro_perception/wipro_perception/rgbd.py) uses sensor-data QoS and an exact timestamp synchronizer with a queue of eight image pairs. It checks frame identifiers and resolutions, validates camera calibration, and looks up TF at the image timestamp. A `CameraInfo` message supplies the fixed calibration for matching dimensions and frame. It is not a third synchronized image stream.

For pixel coordinates $(u,v)$, axial depth $d$, and intrinsics $(f_x,f_y,c_x,c_y)$, the optical point is

$$
\mathbf{p}_C =
\begin{bmatrix}
(u-c_x)d/f_x\\
(v-c_y)d/f_y\\
d
\end{bmatrix}.
$$

The world point follows

$$
\mathbf{p}_W = R_{WC}\mathbf{p}_C+\mathbf{t}_{WC}.
$$

Axial depth is used directly for optical Z. Substituting radial range in this equation would produce increasing errors away from the image center. The [geometry module](../ros2_ws/src/wipro_perception/wipro_perception/geometry.py) precomputes camera rays and applies the rigid transform. Invalid or nonfinite depth fails the workspace gate.

Intrinsics come from the simulated sensor, and extrinsics come from its configured pose and TF. This is a known simulation calibration. The independent projection/depth check validates the implementation of that calibration. A real camera would require intrinsic calibration, distortion handling and measured extrinsics.

### 5.3 Training data and split design

The learned component is a four-class pixel classifier for background, cereal, tea and juice. Training examples are collected from the same simulated camera used during execution. [The collector](../ros2_ws/src/wipro_perception/wipro_perception/collect.py) moves cartons between randomized layouts and labels visible depth points using the known carton volumes. Ground-truth geometry therefore supplies synthetic supervision during dataset generation.

| Dataset setting | Value or method |
|---|---|
| Dataset seed | 419 |
| Training / validation / test layouts | 108 / 24 / 36 |
| Layout generation | Separate random sequences for each split |
| Products per ordinary layout | One, two or three distinct products, with probabilities 0.20 / 0.35 / 0.45 |
| Depth positions | X sampled from 0.618 to 0.689 m |
| Lateral positions | Three shelf slots with ±32 mm jitter |
| Shelf selection | Lower or upper support, subject to layout placement |
| Empty-scene check | One test layout |
| Labeling tolerance | 2 mm around known carton volumes, with support-boundary exclusions |
| Minimum visible labeled pixels | 150 per included product |

The split is by layout before pixel sampling. Randomly splitting pixels from the same rendered image would allow almost identical scene information into both training and testing. Layout separation gives a more meaningful test of position and occupancy changes, although all splits still share the same simulated world and appearance family.

For each training image, sampling uses the original colors and two augmented versions. Augmentation applies a global gain from 0.70 to 1.27, channel gains from 0.88 to 1.12, and offsets from −6 to +7 intensity values. Sampling caps per variant are 300 background pixels and 140 pixels per product class. The resulting dataset contains 198,840 samples.

| Sample class | Count |
|---|---:|
| Background | 97,200 |
| Cereal | 31,920 |
| Tea | 36,540 |
| Juice | 33,180 |

The [dataset manifest](../artifacts/perception/dataset-manifest.json) records layouts, split membership and generation settings. The model metadata stores its manifest hash, seeds, class order and feature version. Raw image arrays are regenerable runtime data rather than a required download in the repository. During collection, cartons are parked before rearrangement to avoid transient overlap, and the collector restores the configured stock arrangement.

### 5.4 Features, classifier and computational choice

Each pixel receives eight features

1. Three RGB channel ratios, normalized by their sum.
2. Three channel ratios from a 5 × 5 local color average.
3. Maximum channel value as brightness.
4. Saturation computed from maximum and minimum channel values.

Channel ratios reduce sensitivity to common brightness changes. The local average helps with small rendered details, while brightness and saturation retain information lost by normalization. Pixel coordinates are excluded, so the classifier cannot learn that a SKU always belongs at a particular image location.

[Training](../ros2_ws/src/wipro_perception/wipro_perception/train.py) uses OpenCV `RTrees` with 36 trees, maximum depth 11, minimum sample count 6 and random seed 517. OpenCV uses two threads. The recorded forest fit takes 16.570 s. The serialized [model](../ros2_ws/src/wipro_perception/models/shelf_forest.xml.gz) and [metadata](../ros2_ws/src/wipro_perception/models/shelf_forest.json) are checked in.

The choice matches the controlled appearance of three distinct cartons and the CPU-only requirement. It provides an actual trained model with a small artifact and inexpensive retraining. A larger pretrained detector or segmentation network would become more useful as packaging, lighting, category count and background diversity increase. Those changes would also require a more varied dataset. OpenCV documents the implemented ensemble through its [RTrees interface](https://docs.opencv.org/4.x/d0/d65/classcv_1_1ml_1_1RTrees.html).

### 5.5 From pixel labels to a robot target

Inference first projects depth into `world` and restricts pixels to the full shelf-opening volume, from `[0.495, -0.397, 0.321]` to `[0.88, 0.397, 1.013]` m. This removes points outside the shelf workspace, including the tray and distant background. Robot links entering that volume can still pass the geometric gate, so the observation posture also matters for visibility. The region covers the shelf, including rearrangements, rather than separate windows around nominal SKU positions.

The [detector](../ros2_ws/src/wipro_perception/wipro_perception/detector.py) then follows these steps

1. Predict forest votes for workspace pixels and retain a winning class only when its vote share is at least 0.65.
2. Apply a 3 × 3 elliptical morphological close to each product mask and find 8-connected components.
3. Inspect components in descending area, requiring at least 120 pixels.
4. Fit the exposed front face from the component's depth points.
5. Return at most one valid detection per product class.

The front face is the negative-X side of an upright carton. The fit uses the 12th percentile of world X to locate the front surface, retains points within ±4 mm of that surface and requires at least 50 such points. The 2nd and 98th percentiles along Y and Z give robust face bounds. Their midpoint gives the face center, with median X for surface depth. Observed extents must be at least 58% of the expected face size and at most the expected size plus 12 mm.

If the estimated front-face center is $\mathbf{p}_F$ and carton depth is $s_x$, its box center is

$$
\mathbf{p}_B=\mathbf{p}_F+
\begin{bmatrix}s_x/2\\0\\0\end{bmatrix}.
$$

The published detection contains this center, known dimensions, product ID, image timestamp and an identity box quaternion. Its score is mean forest vote agreement over selected pixels. This score is useful for filtering, but has not been calibrated as a probability of detection correctness.

The robot requires a 6D tool pose. Translation is estimated from the camera. Box orientation is assumed upright and axis aligned, as established by the stocking arrangement. The cup is then assigned a fixed orientation facing the shelf. Thus the system constructs a task-valid 6D target from measured translation and explicit orientation constraints. It does not estimate arbitrary package rotation from the image.

![Detections after shelf rearrangement](../artifacts/perception/live-rearranged.png)

*Live rearrangement check. Class identity and depth fitting follow moved stock within the shelf workspace.*

### 5.6 Timing and observation policy

The perception node requests work at up to 4 Hz. Recorded median processing time is approximately 307 ms on the test set, so actual CPU inference throughput is around three frames per second under those conditions. A 10 Hz camera does not imply a 10 Hz detector.

The executor observes stationary stock from its observation posture, then completes a planned pick. It obtains a new frame before the next item. This timing is suitable for a static shelf. Tracking a moving object or performing image-based visual servoing would require a different control loop and latency analysis. Overlay rendering is skipped when there is no subscriber to reduce unnecessary work.

## 6. Inverse kinematics and collision-aware motion

### 6.1 Solver selection and what IK establishes

The running MoveIt configuration uses `kdl_kinematics_plugin/KDLKinematicsPlugin` for `ur_manipulator`. KDL is a numerical IK solver supplied through MoveIt. Given the forward-kinematics map $F(\mathbf{q})$, IK searches for joint values satisfying

$$
F(\mathbf{q}) \approx T_{\mathrm{goal}}
$$

within the robot's joint limits. A numerical solver uses a seed to select a nearby solution branch. Several arm configurations can reach the same tool pose, so seed choice can materially affect the resulting elbow and wrist arrangement. The integration follows MoveIt's [kinematics configuration](https://moveit.picknik.ai/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html).

KDL was retained because it is available in the official configuration and can be exercised through standard MoveIt services without introducing another robot model or generated solver. An analytical UR solver or IKFast could reduce solve time and make branch enumeration more explicit. That substitution would need its own configuration, singularity and path-continuity validation. This project has not benchmarked alternative solvers.

The [motion client](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/motion.py) requests IK with

- Group `ur_manipulator` and link `tool0`.
- A pose in `world`.
- Collision avoidance enabled.
- A two-second solver timeout.
- A task-specific seed or the current measured joints.

Collision-aware IK checks the candidate robot configuration. A valid IK endpoint still needs a valid route from the current state, which is the motion planner's responsibility.

### 6.2 Tool offset and orientation

The cup tip is 94 mm along positive `tool0` Z. The shelf tool quaternion is `[0, √0.5, 0, √0.5]` in XYZW order. It rotates positive tool Z onto positive world X, facing the carton front.

For a front-face X coordinate $x_F$, tip offset $l=0.094$ m and desired tip-to-face gap $g$, the flange target is

$$
x_{\mathrm{tool}}=x_F-l-g.
$$

The approach holds the detected face-center Y and Z. The pregrasp gap is 105 mm and the nominal seal gap is 8 mm. For a carton centered at X = 0.640 m with depth 0.080 m, its front face is X = 0.600 m. The resulting flange targets are X = 0.401 m for pregrasp and X = 0.498 m for sealing. Treating the detected face point itself as the flange target would put the cup deep inside the carton.

The current implementation expresses the cup offset explicitly while planning for `tool0`. A named TCP frame is also present in the URDF. A broader tool library could move this relationship into a configurable end-effector planning interface.

### 6.3 Seeds, angle equivalence and continuity

Separate shelf and tray seeds bias the solver toward useful elbow-up configurations.

| Joint, in configured order | Shelf seed, rad | Tray seed, rad |
|---|---:|---:|
| Shoulder pan | Computed from target XY | Computed from target XY |
| Shoulder lift | −1.65 | −1.10 |
| Elbow | 1.70 | 1.20 |
| Wrist 1 | −0.10 | 0.20 |
| Wrist 2 | 1.10 | −0.55 |
| Wrist 3 | −1.57 | −1.57 |

The pan seed is `atan2(y, x) - 0.3`. This is a scene-specific branch heuristic, not a general optimal-posture calculation. It was selected after a less suitable branch brought the forearm toward the tray during return.

Revolute IK may return a physically equivalent angle displaced by almost $2\pi$ from the seed. The client considers equivalent angles within two turns and selects the nearest seed-relative value that lies inside the URDF hard limits and any tighter soft limits. It reads those limits from the active robot description. This reduces unnecessary full-turn joint motion without discarding the configured limits.

Cartesian segments impose a separate continuity requirement. Each adjacent joint step is checked, because a valid endpoint does not prevent an intermediate IK branch jump. The upper-shelf lift also retreats 80 mm in X while rising. That geometry change keeps the motion away from a difficult near-extension region found during commissioning.

### 6.4 Joint-space transfer and Cartesian local motion

The executor uses two planning modes.

| Mode | Where used | Reason |
|---|---|---|
| OMPL joint-space planning, default RRTConnect | Observation return, pregrasp and transfer above the tray | The arm can route around fixtures without a prescribed straight tool line |
| Collision-checked Cartesian interpolation | Final approach, lift, shelf withdrawal, tray descent and clearance | Local tool motion must respect shelf and tray geometry |

For joint-space planning, the start state is measured, target joint constraints use ±0.003 rad tolerance, and each task request allows five seconds with three planning attempts. The executor can make up to three requests if planning fails before execution. These are bounded retries of a stochastic planner. An execution failure propagates to the fault path.

Task velocity and acceleration scaling is 0.17, with 0.13 for return. These settings favor reliable demonstration motion over throughput optimization.

Cartesian requests use a maximum translational interpolation step of 8 mm, collision checking, velocity/acceleration scaling of 0.16 and a `tool0` speed limit of 0.12 m/s. The relative jump threshold is zero, while an absolute revolute threshold of 0.16 rad is requested. An additional client-side check rejects adjacent joint differences above 0.17 rad.

A Cartesian result is accepted only with a success code, fraction of at least 0.999 and at least two trajectory points. Partial paths are rejected before execution. The distinction matters because an API can return a useful partial trajectory even when the requested endpoint is unreachable.

### 6.5 How collision avoidance works

Collision avoidance combines the robot collision model, a maintained planning scene, state checking and path checking.

1. The official robot collision geometry and the cup's collision cylinders represent moving robot bodies.
2. Fixed shelf, tray, floor and camera boxes are loaded into MoveIt.
3. Fresh detections update visible, unplaced carton boxes before a pick.
4. On grasp, the selected carton becomes an attached body on `wipro_suction_cup`. Its dimensions increase by twice the 12 mm carry margin, adding 12 mm on every face.
5. The supporting shelf-board contact is temporarily allowed only for that carton during initial lift. Only the cup is a touch link.
6. The previous Allowed Collision Matrix is restored in a `finally` block after the lift, before shelf withdrawal.
7. Following release, the attached body is removed and a nominal-size world object is added at the commanded resting position in the tray.

The support exception addresses a modeling issue. A padded attached carton initially overlaps the board it rests on. Globally disabling shelf collision checks would conceal unrelated collisions. The narrow object/board exception allows the initial departure while preserving checks against other geometry.

OMPL's `longest_valid_segment_fraction` is set to 0.001 in the [project override](../ros2_ws/src/wipro_cell_bringup/config/moveit_cell.yaml). This increases checking resolution for edges through the robot state space. It is a fraction of the state-space extent, not a fixed distance in metres. It was tightened after narrow fixture-edge collisions appeared with coarser checking. MoveIt's [OMPL documentation](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html) describes this resolution parameter.

The commissioned pipeline also uses start-state collision checking and solution validation. The separate commissioning verifier samples planned/interpolated joint states using `/check_state_validity`. Its 0.04-rad sampling is an additional test of recorded commissioning routes, separate from the runtime Cartesian step and OMPL resolution.

The current obstacle model is configured geometry plus observed known cartons. The camera is not feeding a general occupancy map or OctoMap. A new unmodeled obstacle would require additional perception and scene integration. Collision checks are discretized and depend on model accuracy, so they do not constitute a continuous swept-volume guarantee.

### 6.6 Execution feedback and timeouts

Successful planning is followed by a controller/action result and measured-state checks. The client waits for the trajectory controller to be active, requires an accepted execution goal, checks the action status and MoveIt result, then waits for fresh joint feedback within 0.03 rad of the final target. The task computes FK from measured joints and requires tool error within 9 mm and 0.04 rad.

The execution client bounds goal acceptance at 30 s and result waiting at 120 s. A result timeout requests cancellation. A goal accepted after the acceptance wait expires has a callback that requests cancellation once its handle arrives. Cancellation itself is bounded. These measures reduce the risk of reporting failure while allowing a known late goal to proceed unchecked, although a timeout cannot prove physical motion has stopped.

## 7. Phase 3 — Suction integration and object transfer

### 7.1 End-effector choice and mechanics

The stocked objects are light cartons with broad, exposed front faces. A suction approach can grip a single face without fitting fingers between adjacent packages or under a shelf-supported box. A parallel gripper would be preferable for some porous or irregular products, but would add finger joints, clearance requirements and contact-grasp tuning for this scene.

The [cup description](../ros2_ws/src/wipro_suction/urdf/cup.xacro) contains an adapter, stem and lip, with matching cylinder collision shapes. It has a 0.12 kg mass and explicit inertia. The lip radius is 24 mm and its tip offset is 94 mm. A fixed joint mounts it to `tool0`. `preserveFixedJoint` retains a distinct cup physics link for attachment. Without that setting, fixed-joint reduction can remove the link the plugin expects to use.

The visual cup is represented in both Gazebo and MoveIt. The suction actuation uses a physics constraint, so there are no finger trajectory joints to command.

### 7.2 Seal validation and physical attachment

The C++ `SuctionSystem` is a Gazebo world system. It processes requests in `PreUpdate`, where changes to the entity/component state can be made in step with simulation updates. Its transport callback queues bounded messages under a mutex. The queue holds at most 16 commands and accepts messages up to 160 characters.

For attachment, the plugin finds the actual cup and carton physics links, computes the cup tip and axis in the carton's local coordinates, and checks

| Condition | Implemented bound |
|---|---|
| Cup state | Empty |
| Product | Known configured product with existing simulation links |
| Tip gap from front plane | −2 mm to +17 mm |
| Cup axis alignment with inward face direction | Dot product at least 0.985, approximately 9.9° |
| Lip footprint | Complete 24 mm-radius disk fits inside front-face Y/Z extents |

With carton-local tip coordinate $t_x$ and half-depth $h_x$, the signed gap is $g=-h_x-t_x$. Negative gap denotes penetration. The commanded 8 mm gap lies within the configured capture interval.

After the checks pass, the plugin creates a fixed `DetachableJoint` between the cup and carton. The physics engine retains their current relative pose. Release removes the joint, allowing gravity and contact to settle the carton. Operational picking, transport and release do not assign a carton pose. Gazebo's own [detachable-joint implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/detachable_joint/DetachableJoint.cc) provides the underlying mechanism.

This is an idealized vacuum model. The 17 mm capture gap is a simulation tolerance, not evidence of a real cup sealing through free space. The model does not calculate pressure, leakage, lip deformation, contact force, load limits or slip. The geometric checks prevent arbitrary remote attachment, while the fixed constraint makes lift, collision and release observable.

### 7.3 ROS actuation and acknowledgements

ROS and Gazebo transport are bridged for the two suction topics. The request format is

```text
<token> <operation> <item>
```

Operations are `attach`, `release` and `status`. A response contains the token, `ok` or `rejected`, the held item or `-`, and a reason. The [Python client](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/suction.py) generates a UUID token, resends every 0.4 s, waits up to 5 s, and accepts only a matching-token four-field response. It also checks that the acknowledged held item matches the requested outcome.

The plugin caches the most recent token and response, making immediate retries idempotent for the single-client protocol. This is a one-response cache, not an unlimited transaction history. The order executor owns the gripper during a run.

Attach and release requests while paused are answered with `simulation_paused`. This prevents a timed-out queued actuation from silently taking effect when simulation resumes. The acknowledgement confirms the plugin's accepted state change. It is not an independent vacuum or force measurement, and constraint realization occurs through the physics update.

### 7.4 Keeping grasp transforms consistent

The MoveIt attached body is derived from the detected carton pose and measured tool FK at the seal position. Let $^{W}T_T$ be the tool pose in world and $^{W}T_B$ the observed box pose. Their relative transform is

$$
{}^{T}T_B=({}^{W}T_T)^{-1}\,{}^{W}T_B.
$$

The fixed cup link shares the tool mount frame, so this relative pose also locates the attached collision body in the cup frame. It includes translation and rotation.

For an upright desired release box pose, the tool target is

$$
{}^{W}T_{T,\mathrm{release}}
= {}^{W}T_{B,\mathrm{release}}({}^{T}T_B)^{-1}.
$$

Using the full transform prevents errors caused by rotating a fixed position offset incorrectly or assuming the physical grasp occurred at an exact nominal point. Perception error still affects the estimated relative pose, which is one reason placement is checked independently in Gazebo.

The desired final box center has the selected slot's XY and Z equal to tray-top height plus half the carton height. The release pose places the box 18 mm above that resting height. Gravity then settles it onto the deck.

### 7.5 Pick and placement clearances

The pick sequence lifts by 32 mm before withdrawal. On the upper shelf, the lift also backs away by 80 mm. Withdrawal continues until the carton back clears the shelf-front plane with 45 mm extra clearance. Computing clearance from the carton back accounts for the full payload extent.

Transfer targets lie 140 mm above the release tool pose. The robot descends vertically, releases, and reverses that descent column to clear the tray before returning to observation.

Two simple checks explain the selected release height. The 12 mm padded bottom has 6 mm nominal deck clearance at an 18 mm release gap. For the shortest carton, tea, the lip's lower edge is approximately

$$
0.240+0.070+0.018-0.024=0.304\ \mathrm{m},
$$

which is 14 mm above the 0.290 m tray rim. This addresses a collision found when releasing lower. These are nominal geometric margins, chosen with the recorded localization/tracking performance in mind. They are not a complete uncertainty proof.

## 8. Order orchestration and failure handling

### 8.1 Command validation and inventory

An example order payload is

```json
{
  "order_id": "demo-001",
  "items": ["cereal_box", "tea_box", "juice_carton"]
}
```

The node validates the JSON structure, a nonempty array of string product IDs, uniqueness within the order, configured stock IDs, available tray capacity and cell state. The optional order ID uses 1–64 ASCII letters, digits, dots, underscores or hyphens. If omitted, the node assigns an ID.

Only one pending or active order is allowed. Concurrent orders are rejected. Accepted IDs are remembered until restart, preventing replay from repeating a physical task. Already placed products are also rejected. The retained `placed` map tracks all tray occupancy, while a separate current-order list reports only products completed by that order.

The [executor](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/order_node.py) uses explicit sequential methods and conditional error handling. The brief permits this approach while preferring a state-machine or behavior-tree framework. A small fixed pick sequence remains inspectable without another dependency. Branching recovery, parallel inspection or a larger task repertoire would justify a formal framework.

### 8.2 Readiness and observation

Initial readiness requires the applied scene, measured joints, active controller, a successful empty-cup status request and a fresh world-frame detector message. It is published with transient-local durability so a late subscriber can read it.

Readiness is an initialization and fault latch. It is not a continuously recomputed health monitor. During an order, each operation has its own checks and waits.

Before moving to stock, the node returns to the observation posture and requires a new detection message after observation begins. Acceptable message age is from −100 ms to +900 ms relative to simulation time, allowing small timing skew. Product centers must be finite, frame must be `world`, and score must be at least 0.65.

The initial observation checks all products in the order together. This prevents picking one item and only then discovering that another requested item is absent. Before each later pick, the robot returns to observation and obtains fresh data for that product. The default observation wait is five seconds of wall time.

Fresh messages that lack a requested SKU produce a missing/occluded-product stop. No fresh message at all is treated as a perception-stream fault. This distinguishes unavailable stock from unavailable sensing.

### 8.3 Phase sequence and scene state

| Phase | Main action | Relevant state |
|---|---|---|
| `observe` | Return to observation and acquire new detections | Requested stock verified, visible world boxes refreshed |
| `pregrasp` | Collision-aware IK and OMPL motion to standoff | Cup empty |
| `approach` | Cartesian move to seal pose | Tool FK checked |
| `suction_on` | Attach request and acknowledgement | Physical constraint, then padded MoveIt attachment |
| `lift` | Raise carton from support | Narrow support-contact exception |
| `retreat` | Withdraw whole carton from shelf | Original collision matrix restored |
| `transfer` | OMPL motion above next tray slot | Attached payload checked during planning |
| `lower` | Cartesian descent | Rim/deck clearance retained |
| `suction_off` | Release request and acknowledgement | Attached object becomes tray world object |
| `clear_tray` | Vertical clearance | Tray occupancy retained |
| `return` | Return to observation | Ready for next requested item |

Progress events include `accepted`, `phase`, `detected` and `placed`. Terminal events are `completed`, `stopped`, `rejected` and `failed`. Events carry the order ID and simulation time, and include positions or failure context where relevant.

An order is completed after all requested items are released, the tray is cleared and the arm returns. The `placed` event records a commanded expected resting position. Physical settling is assessed separately by the verifier.

### 8.4 Failure policy and reset

| Situation | Response |
|---|---|
| Invalid payload, unknown/duplicate/placed SKU, replay, full tray, startup or busy cell | Reject order without starting it |
| Fresh observations but requested product absent or occluded | Stop current order and report already completed items |
| Stale/missing stream, IK/planning/execution error, seal failure or scene-update error covered by the task exception path | Publish failure, clear readiness and latch the cell fault |
| Suction timeout | Fail the order with the latest acknowledged held state |
| Motion timeout | Request cancellation when a goal handle is available, then fail |

On operational failure, the executor preserves its latest gripper and tray state. It does not automatically release a possibly suspended carton or attempt an unverified recovery motion. A full `./scripts/sim.sh up` restart restores Gazebo, MoveIt, inventory, accepted IDs and tray occupancy together.

A Gazebo GUI reset alone changes simulation state without reinitializing the ROS task state. Similarly, reapplying nominal collision boxes in the middle of a run could place stale obstacles back on the shelf. The reset policy therefore uses a complete cell restart. This is a deliberate simplification of recovery for the assignment. Persistent state, fault diagnostics and controlled recovery would be required for unattended service.

## 9. Verification method and measured results

### 9.1 Evidence hierarchy and acceptance criteria

Verification progresses from robot motion, through camera geometry and learned detection, to complete physical orders. A successful service call or visually plausible animation is insufficient on its own. The checks inspect measured joints, computed FK, actual planning-scene state and physical Gazebo poses.

The independent [order verifier](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/check_orders.py) sends commands through the public `/order` interface. It reads Gazebo poses only for setup and measurement. Its expected final positions are calculated from tray geometry, slot order and carton height, then compared with both executor status and physical position.

| Verification target | Acceptance condition |
|---|---|
| Camera reconstruction | Known face-point error below 8 mm |
| Live detector | Correct stock identities and centers within 15 mm |
| Commissioning tool pose | Position within 15 mm and orientation within 0.05 rad |
| Order-time visual localization | Center error below 12 mm in the verifier |
| Physical lift | 22–55 mm measured rise |
| Carried scene state | Cup attachment exists, world duplicate absent, padded dimensions correct and original support policy restored |
| Expected tray bookkeeping | Executor's reported position and MoveIt position agree with independent slot calculation within 1 mm |
| Physical final placement | Center error below 20 mm, vertical error below 5 mm and rotation below 0.09 rad |
| Post-release drift | Below 2 mm between two samples |
| End state | No MoveIt attached body and empty acknowledged suction state |

The task's 9 mm / 0.04 rad runtime FK bounds are tighter than the earlier commissioning bounds. Different tolerances belong to different checks. The table reports acceptance criteria, while the following tables report actual observations.

### 9.2 Robot and cell commissioning

| Test stage | World objects checked | Motions | Measured tool-position error for four approach goals |
|---|---:|---|---|
| [Pre-camera cell](../artifacts/cell/cell-check.json) | 19 | Four approaches and return | 1.205, 2.591, 0.857, 1.524 mm |
| [Camera-equipped regression](../artifacts/perception/cell-regression.json) | 21 | Four approaches and return | 1.038, 1.234, 1.679, 0.930 mm |

Both records report successful plans and execution, stable shelf stock, and rejection of the deliberately colliding goal without execution. In the camera-equipped regression, the five routes have 206, 51, 54, 135 and 270 collision-state samples respectively. These are commissioning observations for known targets, not completed picks.

The [camera projection check](../artifacts/perception/camera-check.json) measures errors of 1.105 mm for cereal, 1.037 mm for tea and 0.375 mm for juice. It also records optical frame, depth encoding, intrinsics and a 0.1 s simulation-time image interval.

### 9.3 Learned perception evaluation

The [training report](../artifacts/perception/training-report.json) evaluates the complete detector, including segmentation and geometric postprocessing. A correct-class prediction is matched to a reference 2D bounding box at IoU ≥ 0.5. Unmatched predictions count as false positives and missed products as false negatives. Localization errors are computed for matched detections against known front-face centers.

| Metric | Validation | Held-out test |
|---|---:|---:|
| Layouts | 24 | 36 |
| Empty layouts | 0 | 1 |
| Product instances / true positives | 55 / 55 | 72 / 72 |
| False positives / false negatives | 0 / 0 | 0 / 0 |
| Precision / recall at IoU 0.5 | 1.000 / 1.000 | 1.000 / 1.000 |
| Mean matched 2D box IoU | 0.9947 | 0.9942 |
| Front-center error, median | 2.334 mm | 2.212 mm |
| Front-center error, 95th percentile | 2.727 mm | 2.803 mm |
| Front-center error, maximum | 2.803 mm | 2.893 mm |
| Processing time, median | 310.3 ms | 306.7 ms |
| Processing time, 95th percentile | 347.3 ms | 367.0 ms |

Test instances comprise 23 cereal, 21 tea and 28 juice cartons. The reported IoU is a 2D bounding-box metric, not a segmentation-mask IoU or a 3D box-overlap metric.

The [live ROS check](../artifacts/perception/live-check.json) separately tests nominal, rearranged and missing-juice layouts. It confirms that positions change with the scene and that the removed product is absent from detections. Its largest center error is 2.801 mm.

The [vision-to-motion check](../artifacts/perception/vision-approach.json) then reads the cereal detection and commands a flange standoff 170 mm in front of its measured face. The reached tool pose is 2.061 mm from that approach target. This is an intermediate camera-to-planner integration test, preceding the final cup-offset grasp logic.

Perfect measured precision and recall on this test set reflect a small controlled problem. The set varies occupancy and translation, but retains the same three appearances, shelf environment and upright orientation. It contains only one empty layout and does not establish broad background rejection or real-world generalization.

### 9.4 End-to-end orders

The final three recorded scenarios each transfer all three products. The split scenario uses two accepted orders on one stocked cell.

| Scenario and evidence | Requested sequence | Simulation duration | Wall duration | Maximum final center error |
|---|---|---:|---:|---:|
| [Nominal](../artifacts/orders/nominal.json) | Cereal → tea → juice | 89.194 s | 89.986 s | 1.886 mm |
| [Shifted stock](../artifacts/orders/shifted.json) | Tea → juice → cereal | 103.452 s | 103.979 s | 1.891 mm |
| [Consecutive orders](../artifacts/orders/split.json) | Juice, then a second order for cereal → tea | 104.196 s | 104.864 s | 1.886 mm |

Durations cover the successful accepted-to-completed order interval, including both orders for the split run. They exclude startup and preceding negative tests. Wall time and simulation time are recorded separately because graphics and CPU load can change the real-time factor. Planner randomness and route differences also affect duration.

In the shifted scenario, tea moves from XY = (0.640, 0.200) m to (0.674, 0.160) m, approximately 52.5 mm laterally in the shelf plane. The robot observes and picks the shifted carton. Combined with the changed request sequence, this tests dependence on camera measurements and order contents.

Across the nine transfers, measured lift ranges from 31.953 to 32.018 mm for a 32 mm command. Every carried object is observed attached to `wipro_suction_cup` in MoveIt, with the 12 mm per-face expansion, absent from the world-object list, and with the original support collision policy restored.

After release, all nine cartons are upright in their expected slots. The largest reported rotation error is below 0.0001°, and measured drift between the two post-release samples is zero. The latter is a short settling check on an idealized rigid-body simulation. It does not establish long-duration stability under disturbance.

### 9.5 Negative and fault-path checks

The nominal scenario checks unknown product and duplicate-product rejection. It moves juice away, submits an order containing cereal and juice, and verifies that the order stops in observation with no completed picks. It then restores stock and runs the successful order. Suction requests are rejected when the cup is distant and when simulation is paused.

Nominal, shifted and split scenarios exercise rejection of an overlapping order and replay of an accepted order ID. The split scenario also rejects an already placed product between its two successful orders. These cases verify that the node handles more than the single successful demonstration path.

Three focused [unit regressions](../ros2_ws/src/wipro_cell_bringup/test/test_order_failures.py) cover a lookup error after grasp, the distinction between missing stock and a missing stream, and cancellation of a late-accepted trajectory. These tests cover particular error paths. They do not inject every possible transport, physics or controller failure.

### 9.6 Demonstration artifact

The [93.6-second demo](../artifacts/demo/ur5e-demo.mp4) shows the nominal order at actual speed. It uses 1600 × 900 H.264 video with phase/status information. Its camera inset is identified as a validation frame, so it should be read as perception evidence alongside the running scene rather than as a live inset throughout the recording. The video supports visual inspection, while the JSON records carry the quantitative claims.

## 10. Problems encountered and engineering changes

The development process exposed integration failures that would be hidden by checking only final screenshots. The following changes explain why several implementation choices exist.

| Observed problem | Diagnosis | Final change and rationale |
|---|---|---|
| URDF/SRDF robot-name mismatch | Official launch naming and released semantic model disagreed | Small Xacro wrapper names the robot `ur5e` while including the upstream description |
| Joint feedback arrived before usable control | Broadcaster availability did not establish trajectory-controller activation | Readiness explicitly queries active controller state and waits for its action server |
| Camera geometry appeared correct but cereal depth was wrong | The nearer arm surface occluded the expected face pixel | Move the mount to a side view and validate RGB, projected pixels and depth together |
| Image coordinates risked being interpreted in the mount frame | Gazebo camera and ROS optical conventions differ | Publish the optical transform and require consistent image/calibration frame IDs |
| Detection could become tied to stock position | Nominal layout alone is a weak test | Use layout-level dataset splits, exclude pixel-coordinate features, and evaluate moved/missing stock |
| A reachable endpoint still had a blocked approach or return | An unfavorable elbow branch swept the forearm toward tray geometry | Bias IK toward elbow-up configurations and retain path collision checks |
| Upper-shelf lift lost a continuous solution | Near-extension geometry made the requested straight rise difficult | Back away 80 mm during the 32 mm lift and reject incomplete Cartesian results |
| Grasp handoff produced a rejected MoveIt scene update | Attachment had already removed the same-ID world object | Rely on attachment's world-to-attached transition instead of removing it twice |
| Fixed-joint reduction obscured the cup physics link | Gazebo could lump a fixed child into its parent | Preserve the mount joint so the plugin has a distinct cup body |
| Nominal carried geometry allowed a close physical shelf graze | Localization and tracking differ from exact planner geometry | Expand the carried MoveIt box by 12 mm on each face and check it during transport |
| Padded carton initially intersected its own support | Carry padding extends below a resting carton | Temporarily permit only the carton/support pair during lift and restore the previous matrix |
| Low release pose risked cup/rim contact | The shortest carton put the cup close to the tray rim | Release 18 mm above rest, retaining nominal lip and padded-body clearance |
| Return trajectory approached controller tracking limits | Motion speed and arm configuration challenged the simulated controller | Use conservative return scaling while retaining controller tolerance and measured endpoint checks |
| Nominal scene reapplication could invalidate a running task | Resetting only one representation loses grasp/tray consistency | Apply the initial scene once and require a full-cell restart for reset |
| A late action acceptance could outlive the wait | Timeout can occur before the client receives the goal handle | Register cancellation on late acceptance and preserve task fault state |

The implementation also went through an independent agent review and a subsequent review of the fixes. The review led to stronger checks around failure handling, asynchronous waits, planning-scene custody and independent placement verification. The final evidence was regenerated after the functional fixes. These reviews improve traceability but do not replace the measured checks or establish industrial reliability.

## 11. Limitations and extensions

| Current assumption or limit | Consequence | Next engineering step |
|---|---|---|
| One carton per SKU and three tray slots | Duplicate quantities and replenishment are unsupported | Instance IDs, quantity-aware inventory and tray-packing logic |
| Upright, axis-aligned stock with known dimensions | Orientation is constrained rather than visually estimated | Fit planes/box axes or use a 6D pose estimator, then generate compatible grasps |
| Three visually distinct simulated products | Similar packaging or changed lighting can confuse the classifier | Broader synthetic/real data, harder negative examples and alternative model evaluation |
| Fixed calibrated camera, idealized rendered depth | Real calibration and depth errors are unmeasured | Calibrate hardware, model noise/distortion and evaluate transform uncertainty |
| Static known fixture geometry | New obstacles are absent from the planner | Occupancy mapping or additional obstacle detection and scene updates |
| Fixed-joint suction with geometric capture bounds | Vacuum force, compliance, leakage and slip are unmodeled | Compliant contact and load-aware suction model, with actual vacuum sensing on hardware |
| Discrete motion collision checks and heuristic margins | No continuous-collision or uncertainty guarantee | Swept-volume checking and margin selection from measured error distributions |
| Expected tray placement maintained by the executor | Task completion lacks independent runtime placement sensing | Observe the tray and verify grasp/release before confirming success |
| Sequential task and restart-based recovery | Limited unattended fault recovery | Explicit recoverable states, persistent inventory and typed task actions |
| Three final scenarios | Reliability outside those conditions is unquantified | Repeated randomized order trials, failure-rate reporting and perturbation tests |

The current architecture provides places for these extensions. Perception publishes a standard detection message, the gripper has a command/acknowledgement boundary, and scene updates are separated from the task sequence. Each extension would still need its own data, acceptance criteria and verification.

## 12. Reproduction procedure

### 12.1 Build and launch from source

Use an x86-64 Linux desktop with Docker Engine, the Compose plugin, X11 or XWayland, and `xauth`. The scripts support the tested Ubuntu 26.04 host by keeping the robotics environment in Ubuntu 24.04.

From the repository root

```bash
./scripts/sim.sh build
./scripts/sim.sh up
./scripts/sim.sh focus
./scripts/sim.sh exec ros2 topic echo /order_status
```

`up` builds the ROS overlay and recreates the development container. Wait for readiness in another terminal

```bash
./scripts/sim.sh exec ros2 topic echo /cell/orders_ready std_msgs/msg/Bool \
  --qos-durability transient_local --filter 'm.data' --once --timeout 60
```

Then submit an order

```bash
./scripts/sim.sh exec ros2 topic pub --once /order std_msgs/msg/String \
  '{data: "{\"order_id\":\"report-demo\",\"items\":[\"cereal_box\",\"tea_box\",\"juice_carton\"]}"}'
```

Success ends in a `completed` event after return to observation. Restart with `./scripts/sim.sh up` to restore stock.

### 12.2 Reproduce component checks and training

Run component checks on a fresh cell, separately from order execution or other tools that move the robot/products

```bash
./scripts/sim.sh check-cell
./scripts/sim.sh check-camera
./scripts/sim.sh check-perception
./scripts/sim.sh check-vision-motion --item cereal_box
```

The packaged model loads automatically. To regenerate its training data and evaluation

```bash
./scripts/sim.sh collect-data
./scripts/sim.sh train-detector
cp .runtime/perception-data/manifest.json artifacts/perception/dataset-manifest.json
./scripts/sim.sh up
./scripts/sim.sh check-perception
```

Collection writes raw arrays and a generated manifest under `.runtime/perception-data`. Training updates the model, its metadata and the training report. The explicit copy step refreshes the checked-in manifest so its hash matches the newly trained model metadata. These commands move stock for data generation and must be run without an active order.

### 12.3 Reproduce the final scenarios

Each scenario consumes stock, so start a fresh cell before each

```bash
./scripts/sim.sh up
./scripts/sim.sh check-orders nominal
./scripts/sim.sh up
./scripts/sim.sh check-orders shifted
./scripts/sim.sh up
./scripts/sim.sh check-orders split
```

The fault-path regressions can be run in the configured development container

```bash
./scripts/sim.sh exec python3 -m unittest discover \
  -s /workspace/ros2_ws/src/wipro_cell_bringup/test
```

### 12.4 Review the prebuilt image

The public image is [astbruh/ur5e-retail-pick-and-place on Docker Hub](https://hub.docker.com/r/astbruh/ur5e-retail-pick-and-place). It includes source, installed project packages and the trained detector. Follow the [review guide](container-review.md) for display setup and order commands.

The published executable snapshot used for peer review has source tag

```text
astbruh/ur5e-retail-pick-and-place:sha-5e12abe3d6bc5a924f392aa8b43554ddfe442520
```

Its published image digest is

```text
sha256:43c81c1e0ca44fc0c31e7a49c0341a9d428f07d004ee140c438b8c9219997bf5
```

The `review` tag is a convenient moving tag. The digest identifies that exact image. The image packages the implementation before this report expansion, so the repository remains the source for the latest report. The recorded source-based experiments in Section 9 are retained as their own evidence set.

## 13. Implementation map and references

### 13.1 Where to inspect each claim

| Topic | Source or artifact |
|---|---|
| Scene dimensions, task margins, camera pose and IK seeds | [cell.yaml](../ros2_ws/src/wipro_cell_bringup/config/cell.yaml) |
| Gazebo generation and physical properties | [scene.py](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/scene.py) |
| Official launch composition and sensor transforms | [cell.launch.py](../ros2_ws/src/wipro_cell_bringup/launch/cell.launch.py) |
| One-time initial planning scene | [scene_publisher.py](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/scene_publisher.py) |
| RGB-D synchronization and calibration validation | [rgbd.py](../ros2_ws/src/wipro_perception/wipro_perception/rgbd.py), [geometry.py](../ros2_ws/src/wipro_perception/wipro_perception/geometry.py) |
| Training supervision and model fitting | [collect.py](../ros2_ws/src/wipro_perception/wipro_perception/collect.py), [train.py](../ros2_ws/src/wipro_perception/wipro_perception/train.py) |
| Learned inference, face fitting and detection publication | [detector.py](../ros2_ws/src/wipro_perception/wipro_perception/detector.py), [node.py](../ros2_ws/src/wipro_perception/wipro_perception/node.py) |
| IK, planning, execution and timeout handling | [motion.py](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/motion.py) |
| Attached-object transitions and support policy | [grasp_scene.py](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/grasp_scene.py) |
| Order contract, observation, pick and place | [order_node.py](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/order_node.py) |
| Suction physics and protocol | [suction_system.cpp](../ros2_ws/src/wipro_suction/src/suction_system.cpp), [suction.py](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/suction.py) |
| Quantitative perception evidence | [training report](../artifacts/perception/training-report.json), [live checks](../artifacts/perception/live-check.json) |
| Quantitative physical-order evidence | [order records](../artifacts/orders/README.md), [independent verifier](../ros2_ws/src/wipro_cell_bringup/wipro_cell_bringup/check_orders.py) |
| Container construction and launch | [Dockerfile](../Dockerfile), [simulation script](../scripts/sim.sh), [review launcher](../scripts/run-review.sh) |

### 13.2 Upstream references

- [Universal Robots ROS 2 simulation documentation](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_simulation_gz/ur_simulation_gz/doc/index.html)
- [Universal Robots ROS 2 driver, Jazzy branch](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/jazzy)
- [MoveIt kinematics configuration](https://moveit.picknik.ai/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html)
- [MoveIt OMPL planning configuration](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html)
- [ROS coordinate conventions, REP-103](https://www.ros.org/reps/rep-0103.html)
- [ROS depth-image conventions, REP-118](https://www.ros.org/reps/rep-0118.html)
- [Gazebo–ROS bridge, Jazzy branch](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md)
- [OpenCV random forests](https://docs.opencv.org/4.x/d0/d65/classcv_1_1ml_1_1RTrees.html)
- [Gazebo Harmonic detachable-joint source](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/detachable_joint/DetachableJoint.cc)
