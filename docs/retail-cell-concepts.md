# Why this scene exists

The assignment supplies official robot, Gazebo-control, and MoveIt packages.
Their default launch starts Gazebo's empty world. The brief separately asks us
to create a retail shelf with items and permits our own arrangement. We retain
the official robot model and build the missing environment around it.

## Two representations of the same environment

Gazebo needs visual shapes, collision shapes, bodies, inertia, gravity, and
contact behavior. MoveIt needs the robot's configuration and geometry of the
obstacles used for motion planning. Seeing an object in Gazebo does not add it
to MoveIt's planning scene.

Our `config/cell.yaml` is the common geometric source. The launch generates
Gazebo SDF from it; a ROS node converts the same boxes into MoveIt collision
messages. The commissioning check then reads MoveIt's actual scene and compares
the dimensions and positions against the source. It also checks the products'
settled positions in Gazebo.

Sixteen fixed boxes represent the floor, shelf boards, tray, and its legs. Three
dynamic boxes represent cereal, tea, and juice. Box primitives keep the collision
model inexpensive and the world self-contained; detailed retail meshes are not
needed to test this workflow. A future mesh can replace the visual shape while
retaining a simpler collision shape when appropriate.

## Fixed and dynamic bodies

The shelf is static: it acts as an immovable environment body. The products are
dynamic: gravity and contact affect them, and a later grasp can move them.
Disabling gravity or fixing the products to the shelf would obscure whether a
grasp actually supports the item.

For a uniform box with mass `m` and dimensions `x`, `y`, and `z`, we use:

```text
Ixx = m(y² + z²)/12
Iyy = m(x² + z²)/12
Izz = m(x² + y²)/12
```

These inertias are centered on the box and assume a uniformly distributed mass.
They are reasonable simulation assumptions for these simplified packages, not
measured properties of real retail products.

The products start 1 mm above their nominal support height. Gravity settles
them onto the shelf. Reading their positions before and after the approach
sequence checks that the robot did not knock them off or that they did not fall
through a missing collision surface.

## Frame and pose conventions

All cell geometry is axis-aligned and specified in metres in the `world` frame.
The robot base is at the world origin. The shelf is in front of it along positive
X. Lower and upper support surfaces are at 0.32 m and 0.68 m. Products are placed
near the front so a future suction cup can approach an exposed vertical face.

A 6D pose specifies three coordinates and an orientation. We encode orientation
as a unit quaternion in ROS order `[x, y, z, w]`. The product approaches orient
the tool's local +Z axis toward world +X, facing the shelf. The tray approach
points that axis down. The approach location refers to `tool0`, not the future
cup's contact point. A cup extension will require a tool transform and new
clearance checks.

## Inverse kinematics versus planning

Inverse kinematics solves the pose equation: which joint angles place `tool0`
at the requested position and orientation? There can be several solutions or
none. A solution does not by itself prove that the robot is collision-free or
that a safe path exists from the current configuration.

We request collision-aware IK for valid approaches, then ask MoveIt to plan
from measured joint positions. OMPL's default RRTConnect searches the arm's
configuration space. The coordinates of that space are the six joint angles.
It is not simply searching for a line through the shelf's 3D workspace; the
entire arm's geometry moves as those angles change.

IK can return revolute angles a full turn apart. Equivalent angles have the
same endpoint kinematics but can produce unnecessarily long commanded moves.
We select the nearest equivalent to the seed within the URDF's physical and
soft joint limits. The planner still checks the route between configurations.

## Checks that make this claim defensible

The cell check reads the configured scene from MoveIt and verifies all 19
collision objects. It then constructs a deliberately invalid tool goal inside
a shelf board. Collision checking must report shelf contact, and the planner
must reject the goal. That invalid goal is never executed.

For valid goals, we check returned trajectory states and interpolate between
them with a maximum change of 0.04 rad in any joint per sample. We call MoveIt's
state-validity service on those samples before executing. This is a second
discrete check using the same collision scene, not an independent collision
engine or a mathematical continuous-collision proof.

Execution is verified through measured `/joint_states`. Forward kinematics of
the measured angles gives the reached tool position and orientation, which we
compare to the requested pose. Successful planning alone is insufficient.

## Commissioning is separate from perception

Known product locations let us establish that the shelf layout is reachable
before adding a camera. The current nominal object poses and Gazebo truth are
commissioning inputs and evaluation evidence. They are not a replacement for
the required learned perception.

The scene node applies object locations once. Later, perception must update
object estimates, and grasp orchestration must move an item from the world
collision scene to the robot's attached-object state. Continually reapplying
nominal positions would silently undo those updates.

## Interview explanation

“I reused the official UR5e simulation and MoveIt stack. The assignment required
the retail environment, so I built a compact shelf and tray from collision
primitives. A shared YAML definition generates both Gazebo bodies and MoveIt
obstacles. Products have mass and inertia and settle under gravity. I checked
scene consistency, rejected a deliberately colliding goal, and executed four
6D tool approaches with measured joint feedback. These known targets commission
the layout; operational grasp locations will come from the camera.”

Use the measured numbers in `artifacts/cell/cell-check.json` when discussing
accuracy. This stage does not demonstrate perception, contact, grasping, or
successful order fulfillment.
