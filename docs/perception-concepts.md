# RGB-D perception and localization

The camera is fixed at `(-0.30, 0.76, 0.78)` metres in `world` and views both
shelves from the observation posture. A fixed mount keeps the calibration
constant. The first mount was closer to the centerline, where the arm hid the
cereal box. Comparing the RGB image with depth at the projected cereal pixel
showed the occlusion and led to the sideways mount.

Gazebo renders aligned 640 × 480 RGB and depth at 10 Hz of simulation time.
`ros_gz_bridge` supplies the images and `CameraInfo` to ROS. `RgbdStream` pairs
RGB and depth with identical timestamps, checks their size and optical frame,
and looks up TF at that timestamp. The detector processes new frames at up to
4 Hz; its actual rate depends on CPU load.

## Pixels to world coordinates

`CameraInfo` supplies the pinhole intrinsics: focal scales `fx`, `fy` and
principal point `cx`, `cy`. For column `u`, row `v`, and axial depth `d` in metres:

```text
X_camera = (u - cx) * d / fx
Y_camera = (v - cy) * d / fy
Z_camera = d

p_world = R_world_camera * p_camera + t_world_camera
```

Optical axes point right, down, and forward. Gazebo's camera-link axes point
forward, left, and up. The static TF chain
`world → shelf_camera_link → shelf_camera_optical_frame` accounts for the axis
change and mounting pose. Depth is distance along optical Z. Treating it as
distance along a unit-length ray would give a different point away from the
image center.

`check-camera` projects known front-face centers into the image, reads a small
depth patch, and reconstructs the world points. This checks calibration and
frame conventions before evaluating product recognition.

## What the forest learns

The collector varies positions, shelf levels, and which products are present.
It labels visible pixels using the simulated cartons' volumes and projected
depth. Each layout belongs to one data split: 108 training, 24 validation, or
36 test layouts. Training also applies exposure and white-balance variation.

The OpenCV random forest has 36 trees with maximum depth 11. Each pixel supplies
eight features, in this order:

1. Three RGB ratios, each channel divided by the sum of RGB.
2. Three ratios from a 5 × 5 local average.
3. Brightness, the largest normalized channel.
4. Saturation, the difference between largest and smallest channel divided by brightness.

The classes are background, cereal, tea, and juice. A pixel needs at least 65%
of tree votes for its winning class. Small gaps are closed, connected regions
are sorted by size, and the detector checks their depth against known carton
dimensions. It returns at most one carton per product ID inside the configured
shelf volume.

This model fits the controlled scene: three distinct appearances, a fixed
camera, and upright boxes. It trains and runs on the CPU. Similar colors,
strong occlusion, rotated cartons, or real-camera images would need further
data and evaluation. The recorded test covers new layouts of these simulated
products under the same camera model.

## Regions to carton poses

For each candidate region, `DepthProjector` produces world points. The front
face of a shelf-aligned carton lies at low X. `fit_front` takes the 12th
percentile of X and selects points within 4 mm of it. It trims Y and Z outliers,
checks face dimensions, and uses the face midpoint for localization. Half the
known carton depth gives the offset from the face to the carton center.

`/cell/detections` contains that center, dimensions, product ID, confidence, and
camera timestamp in `world`. Orientation is set to the known upright alignment.
This is a translation estimate with an orientation assumption. The carton
rotation is not estimated from the image.

The executor waits for a new detection after observation and accepts frames
less than 0.9 seconds old in simulation time. It refreshes the product's MoveIt
collision pose and subtracts the cup offset to obtain a tool goal. The separate
`check-vision-motion` command places `tool0` 17 cm before a detected face to
test this connection without grasping. With the 94 mm cup extension, its tip
stops about 76 mm from the face.

## Reading the results

The [training report](../artifacts/perception/training-report.json) records
72 matched test detections, zero false positives, and zero misses at bounding-box
IoU ≥ 0.5. Median front-center error is 2.21 mm and the 95th percentile is
2.80 mm. These are simulated held-out-layout measurements.

The [live check](../artifacts/perception/live-check.json) rearranges and removes
cartons through ROS to check that detections follow the visible scene.
[Order verification](../artifacts/orders/README.md) then tests whether those
observations support grasping and placement. Simulator truth is used for labels
and verification; operational detections come from RGB, depth, calibration, TF,
and the product-size catalog.

References: [ROS axes](https://www.ros.org/reps/rep-0103.html),
[depth images](https://www.ros.org/reps/rep-0118.html),
[Gazebo ROS bridge](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md),
and [OpenCV RTrees](https://docs.opencv.org/4.x/d0/d65/classcv_1_1ml_1_1RTrees.html).
