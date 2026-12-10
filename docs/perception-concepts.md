# RGB-D perception and localization

The camera sits beside the robot at `(-0.30, 0.76, 0.78)` metres in `world`.
It views both shelves while the arm is at its start pose. A fixed mount makes
its transform constant. The first mount was closer to the centerline, where
the arm occluded the cereal box. The sensor measured the nearer arm surface
at the expected cereal pixel. We used that evidence and the RGB frame to
move the mount sideways.

Gazebo renders a 640 × 480 RGB image and registered depth at 10 frames per
second of simulation time. The ROS bridge republishes each image and
`CameraInfo`. The subscriber pairs images with identical simulation
timestamps and checks that the calibration matches their resolution and
optical frame. [Gazebo ROS bridge](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md).

## From image coordinates to world coordinates

The camera publishes four relevant pinhole intrinsics. `fx` and `fy` scale
the image axes. `cx` and `cy` locate the principal point. With pixel column
`u`, row `v`, and depth `d` in metres, the point in the camera's optical
frame is

```text
X = (u - cx) * d / fx
Y = (v - cy) * d / fy
Z = d
```

Depth here is the coordinate along optical Z. The optical axes point
right, down, and forward. The Gazebo mount uses forward, left, and up.
The static TF tree accounts for that rotation as well as the mounting pose.
We use `world → shelf_camera_link → shelf_camera_optical_frame` to apply
`p_world = R_world_camera * p_camera + t_world_camera`. MoveIt uses the same
`world` frame. [ROS coordinate conventions](https://www.ros.org/reps/rep-0103.html),
[ROS depth-image convention](https://www.ros.org/reps/rep-0118.html).

The geometry check projects known face centers to the image and reconstructs
each from a small patch of measured depth. Comparing the world point with a
known surface validates the camera geometry before measuring detector error.

## What the model learns

The collector varies product positions and which shelf levels and slots they
occupy. Some products are absent. It uses the simulated cartons' known
volumes and calibrated depth points to label visible pixels automatically.
Each recorded layout belongs to one split. Exposure and white-balance
augmentation is applied to training images.

We fit a random forest with 36 decision trees. Each tree learns splits from
labeled examples. Features are RGB channel ratios, nearby color, brightness,
and saturation. The classes are background, cereal, tea, and juice. At
inference, the trees vote on each pixel. Nearby pixels with the same label
form candidate product regions. The regions use learned appearance plus the
static shelf bounds and the known package size. The replay of rearranged
products checks that the detector follows the image when a box changes
locations. [OpenCV random forests](https://docs.opencv.org/4.x/d0/d65/classcv_1_1ml_1_1RTrees.html).

The model choice fits this cell, where the three packages have distinct
colors and the camera is calibrated and fixed. Its evaluation covers these
simulated cartons and layouts. Similar-colored products, significant
occlusion, rotated products, and the visual differences of real cameras
would require further data and evaluation.

## From a detected region to a tool goal

We project the region's depth into world points. Each package is aligned
with the shelf. Its exposed front face lies at the low-X side of the box.
We estimate that plane from a low percentile of X, then compute the midpoint
of the visible front-face extent in Y and Z. We accept faces only when enough
valid depth supports the expected package dimensions. The box center is half
a package depth behind the measured face.

`/cell/detections` publishes the object center. The orientation is the known
upright shelf orientation. The pose is therefore a measured translation
with an orientation assumption. The approach check reads one fresh
detection, places its goal 17 cm in front of that face, and requests IK and
a MoveIt trajectory. Joint feedback and forward kinematics measure the
reached tool pose. The order executor applies the suction cup's tool offset
and updates the collision scene as each carton is picked and placed.

## Interview explanation

“I collected labeled images by varying shelf layouts in Gazebo and trained
a random forest on local color features. I split the data by layout and
tested separately with moved and absent products. At runtime I combine the
detected region with aligned depth and camera calibration, then use TF to
express the 3D point in MoveIt's planning frame. I used the estimated face
to execute and verify a standoff approach. The pose uses measured position
and the assumption that the cartons sit upright and square to the shelf.”
