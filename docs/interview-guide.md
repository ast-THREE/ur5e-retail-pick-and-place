# Interview guide

Use this as a map through the implementation. Read the named functions and
trace a real order before rehearsing explanations. The
[technical report](technical-report.md) contains the full design and results.

## Trace one product through the system

1. A publisher sends product IDs to `/order`. `OrderNode.on_order` validates the
   JSON, checks capacity and cell state, and queues one accepted order.
2. `OrderNode.run` moves to the observation posture. `observe` waits for fresh
   world-frame detections of the requested stock.
3. `pick` computes a tool pose from the detected face and cup offset. Seeded IK
   chooses a joint configuration, and OMPL plans to the pregrasp. A short
   Cartesian segment takes the cup toward the face.
4. The suction client waits for a matching acknowledgment. Gazebo checks the
   seal geometry and creates a fixed joint. MoveIt attaches its collision box
   to the cup at the saved relative pose.
5. The arm lifts and withdraws until the carton clears the shelf. `place` finds
   the tool pose that puts the carton upright above the next free tray slot.
6. The arm lowers and releases. Gravity settles the physical carton; MoveIt
   records the expected resting box. The cup rises to clear the tray. The
   executor reads a fresh shelf observation and plans directly to the next
   pickup, returning home once all requested items are placed.

The relevant source files are `order_node.py`, `motion.py`, `grasp_scene.py`,
`rgbd.py`, `detector.py`, and `suction_system.cpp`. Their locations are listed in
[the README](../README.md#find-your-way-around-the-source).

## Why this camera and detector?

A fixed RGB-D camera sees both shelf levels from a constant transform. RGB
identifies appearance; registered depth supplies metric coordinates. An
arm-mounted camera would require transforms that change with every arm motion
and a strategy for choosing viewpoints. The fixed mount fits this small cell,
though the arm can still occlude products. The executor observes from home at
the start and from the tray-clear pose between items; it stops if requested
stock is not visible in fresh frames.

The random forest learns eight color and local-color features for three
visually distinct cartons. It is small enough to train and run on the CPU.
Layout splits, absent products, and color augmentation exercise more than one
arrangement. Its results apply to the simulated catalog and camera conditions.
Generalization to similar packaging or real images remains untested.

Depth and calibration measure translation. Carton rotation is assumed upright
and aligned with the shelf, giving the face normal used for grasping. Be clear
about that assumption when describing a six-degree-of-freedom tool goal.
[Perception concepts](perception-concepts.md) walks through the projection math
and the reported errors.

## Why KDL, seeds, and two types of motion?

The project uses the KDL solver supplied by the official MoveIt configuration.
It solves the robot's kinematic chain numerically and avoids maintaining a
separate IK implementation. An analytic UR solver could offer explicit solution
branches; this task uses the packaged solver with tested seeds.

The same pose may have several joint solutions. Shelf and tray seeds bias IK
toward elbow-up postures, and equivalent full-turn angles are normalized near
the seed within joint limits. Collision-aware IK checks the endpoint. OMPL
RRTConnect then searches for a route around fixtures for longer moves.

Close to the shelf or tray, Cartesian interpolation keeps the requested tool
motion predictable. The code rejects incomplete segments and large adjacent
joint changes. The upper shelf lift backs away while rising to avoid extending
the arm further. FK of measured joints checks each reached tool-pose goal;
the joint-space return home uses measured joint convergence.
See [cell motion](retail-cell-concepts.md) for the thresholds and code flow.

## How does collision avoidance include the payload?

The YAML scene gives Gazebo and MoveIt the same fixture geometry. During an
order, observed carton positions refresh the world collision objects. After
suction succeeds, MoveIt attaches the selected box to the cup, so every carried
plan checks the carton as part of the moving body. Its planning box has 12 mm
of clearance beyond each face.

The carton initially touches its supporting board. The lift permits that one
carton-board pair, then restores the collision matrix before retreat. Other
contacts stay checked. After release, the nominal box remains in the world at
its expected tray position and affects later plans.

The planner and additional sampled checks share the configured collision
model. Accuracy depends on that model and its pose estimates. The recorded
checks demonstrate behavior in this cell through discrete state tests and
measured simulated execution.

## Why model suction with a fixed joint?

A suction cup needs access to one exposed flat face of each carton. The plugin
checks the gap, axis alignment, and whether the rim fits on the face before
creating the joint. The physics engine then carries the carton at the existing
relative pose. Release removes the constraint, allowing gravity and contact
to act again.

This approximates a successful vacuum hold. Pressure buildup, leaks, surface
compliance, and payload slip are outside the model. The ROS acknowledgment
confirms the plugin's result, while separate verification checks physical motion.

The client resends a token while waiting. The plugin caches the last reply so
a repeated command does not repeat the operation. Physics changes occur in
Gazebo's update thread. Attach and release requests received while paused are
rejected immediately so they cannot act unexpectedly after resume.

## Why a sequence and JSON topics?

One arm and one cup handle one active order. A short sequence with explicit
phases makes failures easy to locate. Service and action waits spin ROS, so
subscriptions keep processing orders, feedback, and detections. A behavior tree
would become useful if the task gained alternative grasps or recovery branches.

The brief asks for orders on a ROS topic and leaves the message type open.
JSON in `std_msgs/String` is easy to inspect and send from the CLI. The executor
validates it and echoes the order ID in status messages. A typed ROS action
would suit a larger system with a formal cancellation and feedback contract.

Missing stock stops the current order. Motion, seal, or scene uncertainty latches
a fault, clears readiness, and reports the latest acknowledged held product.
Restarting restores physical state and bookkeeping together. The executor does
not attempt recovery without knowing whether the cup still holds a carton.

## Why these dimensions and margins?

| Setting | Reason |
|---|---|
| 8 mm nominal seal gap | Sits within the accepted −2 to +17 mm range, leaving room for observed localization and tracking error. |
| Alignment ≥ 0.985 | Allows about 10° between the cup axis and carton face direction; the rim must also fit inside the face. |
| 32 mm lift | Clears the support board before retreat; the upper shelf also uses 80 mm backoff. |
| 12 mm carry margin | Chosen after a carried tea carton grazed the upper shelf while tracking a tight planned path. It reserves clearance for observed errors. |
| 18 mm release height | Keeps the cup above the tray rim while limiting the drop. The padded carried box stays 6 mm above the deck at the nominal release pose. |
| Three tray slots | Fit the largest carton footprint with clearance. The farther row fills first, and placed cartons remain planning obstacles. |

The tray deck is 240 mm high and the rim is 290 mm high. For tea, the shortest
carton, the nominal cup lower edge at release is
`240 + 70 + 18 − 24 = 304 mm`. Same-row slot centers are 160 mm apart across Y,
leaving 40 mm between two 120 mm-wide cartons.

The tool-to-carton transform saved at grasp explains the placement calculation.
Combining an upright desired carton pose with the inverse grasp transform gives
the required release tool pose. This accounts for where the cup actually met
the detected box instead of assuming their centers coincide.

## Why Docker and the official robot packages?

Docker keeps Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, and MoveIt together on
the Ubuntu 26.04 development laptop. The desktop still provides graphics and
Docker. The published image includes source, model, and built packages for review.

The official UR description and controls supply robot geometry, limits, and
simulated joint feedback. A small wrapper mounts the cup and matches the
URDF/SRDF robot name. Shared YAML supplies the custom shelf and tray geometry
to both Gazebo and MoveIt. This keeps the assignment work focused on perception,
gripping, scene updates, and order execution.

## Which measurements support the result?

- [Camera and perception records](../artifacts/perception/README.md) cover
  projection, held-out layouts, and live moved or absent products.
- [Cell checks](../artifacts/cell/README.md) cover scene consistency, a rejected
  shelf-intersecting goal, and known tool approaches.
- [Order scenarios](../artifacts/orders/README.md) use the public order interface
  and independently measure Gazebo poses, lift, release, placement, and drift.
  They also inspect MoveIt's attached body during transport.

The executor's tray state is an expected pose from its placement command.
Gazebo measurements in the verifier check the physical result separately.
A few successful layouts establish that the pipeline works under those
conditions. They do not estimate reliability for arbitrary scenes or hardware.

## Debugging examples worth understanding

**A reachable target can have a blocked straight path.** An early negative-elbow
shelf solution let the forearm clip a tray rim during retreat. Inspecting states
along the line located the contact. Elbow-up seeding gave a clear route while
keeping collision checks enabled.

**Gazebo and MoveIt each need an attachment.** The first grasp succeeded in
Gazebo, but a MoveIt scene update was rejected because attachment had already
removed the same world object. Using MoveIt's attachment operation as the
handoff fixed the update.

**Controller tolerances reveal tracking problems.** A return motion hit the
stock simulated controller's tracking-error limit. A later split-order check
also reached 0.2006 rad against its 0.2 rad limit at 0.13 scaling. Return
velocity and acceleration scaling are now 0.10, with the controller tolerance
and endpoint verification retained.

**Feedback can arrive before the robot is ready to execute.** The joint-state
broadcaster starts independently of the trajectory controller. Readiness also
waits for the active controller and a fresh detector frame. A fresh empty frame
means perception ran and found no products; no frame indicates a stream problem.

**Correct projection does not guarantee visibility.** The initial camera mount
projected the cereal location correctly, but the arm occupied that pixel.
Comparing its RGB appearance and measured depth exposed the occlusion.
