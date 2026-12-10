# Interview guide

## Follow one requested item

1. A ROS 2 publisher sends the requested SKU IDs to `/order`. The executor validates the input and checks that the products are visible from the observation posture.
2. Gazebo sends registered RGB and depth via `ros_gz_bridge`. The trained forest segments the products, and depth plus TF locates the front faces in `world`.
3. MoveIt solves inverse kinematics for a standoff in front of the selected product. OMPL plans a collision-aware joint trajectory to the standoff. The arm then approaches the face along a short straight Cartesian path.
4. The executor requests suction and waits for the matching acknowledgment. Gazebo checks alignment and starts a fixed-joint grasp. MoveIt attaches its own copy of the same box to the cup so later plans check the carried volume.
5. The arm lifts, withdraws beyond the shelf edge, transfers above a free tray slot, and lowers vertically. Releasing removes the Gazebo constraint. Gravity settles the product. MoveIt records the carton at its expected tray slot, the cup rises, and the arm returns to the view posture.

## Design decisions

| Decision | Reason and scope |
|---|---|
| Ubuntu 24.04 and ROS 2 Jazzy inside Docker | The upstream UR and Gazebo packages target this combination. Docker keeps those dependencies together. An x86-64 Linux desktop still provides Docker, the display, and graphics devices. The launcher supports Mesa software rendering. |
| Compose the official UR launch files | The upstream model and controls cover robot geometry, limits, and simulated joint feedback. We added the workcell and cup through a wrapper. The previous empty-world run verified the driver and MoveIt before integrating them into the retail cell. |
| Share fixture geometry in one YAML | SDF represents the physical bodies. The MoveIt planning scene represents collision geometry. Common dimensions and world coordinates allow direct comparison. YAML also separates camera, motion, and product parameters from control logic. |
| Fix the camera to a stand | It sees both shelves from a constant calibration. The observation posture clears much of the view. An eye-in-hand camera would need time-varying TF and a search motion. |
| Train a random forest for the three product appearances | Calibrated color and known carton shapes are useful signals in this controlled environment. The 36-tree OpenCV model trains and runs on the CPU. It would need new data for visually similar products or another camera and lighting setup. |
| Factor the pose into measured translation and a known orientation | RGB identifies the product, aligned depth gives scale, and TF puts the estimate into the robot frame. Shelf cartons are assumed upright and aligned with world axes. This geometry yields a known face normal and a usable six-degree-of-freedom tool goal. |
| Use a suction cup on the visible flat face | A single approach direction fits these cartons and needs access to one face. The actuated vacuum state is idealized as a fixed joint with a seal test. Finger mechanics, vacuum pressure dynamics, and material compliance are outside the model. |
| Use a single-order phase sequence | There is one robot and one cup. The phases have explicit completion and failure conditions with ROS feedback. The synchronous sequence spins ROS while waiting for actions and services, so it still processes incoming messages. A behavior tree would be useful when adding alternative grasps or recovery branches. |
| Use JSON on `/order` and a correlated status topic | The brief specifies a ROS topic and leaves the message type open. JSON is easy to send from the ROS CLI. One operator and one active order make a small schema sufficient. A typed ROS action would make cancellation and feedback part of the interface for a larger cell. |
| Use seeded IK and two motion types | A six-axis arm can reach the same Cartesian goal with several joint configurations. The elbow-up seeds improve shelf and tray clearance. OMPL can move around fixtures on long transfers. Cartesian interpolation controls the sweep near the shelf and tray. A partial segment is discarded. The upper shelf lift moves back as it rises, away from full extension. |
| Transfer custody in both simulators | Gazebo's fixed joint produces physical transport. MoveIt's attached collision body gives those plans a volume. The initial lift temporarily permits the carton to touch its own board and restores the collision matrix before retreat. |
| Reserve tray slots in a fixed order | Three slots support the largest carton footprint with clearance. The farther row is filled first. Placed cartons remain obstacles for later items. Product geometry and expected slot pose bound the final placement in this controlled cell. |
| Stop on uncertain motion or grasp | After a command or scene failure, the executor reports the phase and latest acknowledged gripper state. It avoids blind recovery moves and requires a launch reset. A missing product stops the current order without latching a motion fault. |

## Geometry and margins

- The 8 mm nominal seal gap is near the midpoint of the accepted −2 to
  +17 mm gap. It leaves room for the measured camera error and controller
  tracking, while the rim must fit inside the face. A normal alignment of
  at least 0.985 allows about 10° of angle error.
- After grasping, forward kinematics gives the current tool pose in world.
  Use it and the detected carton pose to save the tool-to-carton transform.
  Multiplying an upright desired carton pose by the inverse of that
  transform gives the release tool pose.
- During transport the MoveIt box extends 12 mm beyond every carton face.
  A tight planned transit had let the measured tea carton graze the upper
  shelf as the arm tracked its trajectory. We chose the margin empirically
  for the observed localization and tracking deviations. It leaves 6 mm
  above the tray deck at nominal release. Gazebo's collision bodies and
  resting MoveIt boxes use the nominal carton dimensions.
- The tray deck is 240 mm high and its rim is 290 mm high. For tea, the
  shortest carton, the nominal lower edge of the cup is 240 + 70 + 18 − 24
  = 304 mm at release. The 18 mm drop therefore keeps the cup above the rim
  while limiting the contact drop. Same-row slot centers are 160 mm apart
  across Y, providing 40 mm of spacing between 120 mm cartons.

## Measurements and their boundaries

- The calibration check compares a few known rendered face points with
  reconstructed world points. The dataset test scores segmentation and
  localization on held-out layouts of the same three products. A live test
  moves the products and verifies that the coordinates follow them.
- The order verifier consumes the same public ROS interface as a user sends.
  It uses Gazebo pose feedback as an independent measurement for this test,
  along with MoveIt's actual attached-body state. It reports measured rise,
  final center and orientation error, and drift after release.
- The task executor observes the shelf, commands release above the tray and
  keeps expected tray occupancy in the planning scene. The gazebo measurement
  is separate from that runtime bookkeeping. A physical cell would need grasp
  and placement feedback, calibration uncertainty and appropriate safety controls.
- Several runs on known layouts establish that the pipeline works in these
  conditions. They do not estimate operational reliability across new scenes,
  real products, arbitrary rotations, or hardware.

## Debugging examples

- **A target can be reachable while its straight path is blocked.** The first
  negative-elbow shelf solution let the forearm clip a tray rim during retreat.
  Inspecting valid joint states along the requested line located the contact.
  Seeding elbow-up IK gave a clear path while retaining collision checks.
- **There are two meanings of attached.** The first suction run confirmed the
  Gazebo grasp. MoveIt rejected the scene diff because attachment had already
  removed the world object. Relying on that attachment operation fixed the handoff.
- **Preserve the path tolerance.** A return trajectory reached the stock simulated
  controller's tracking-error limit during development. Conservative return scaling
  keeps the useful tolerance and the measured endpoint check.
- **Separate feedback from command readiness.** The joint-state broadcaster
  can run before the trajectory controller starts. The ready flag also
  requires the active controller and a fresh detector frame. A fresh
  empty frame means the sensor ran and saw no requested stock.
- **Treat perspective and visibility separately.** The initial camera placement
  met the geometry requirements but the arm blocked cereal in the home posture.
  Comparing projected pixels, depth and RGB showed what was actually in view.
