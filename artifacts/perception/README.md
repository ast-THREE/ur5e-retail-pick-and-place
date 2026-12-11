# Perception and vision-driven motion results

The official UR5e, fixed RGB-D camera, OpenCV detector, and MoveIt run inside
the Ubuntu 24.04 / ROS 2 Jazzy container. The detector artifact and these
records are tracked in the repository.

| Check | Result |
|---|---|
| Calibrated RGB-D geometry | 3 product faces, 1.11 mm maximum reconstruction error |
| Training | 108 layouts, 198,840 labeled pixel samples, 16.6 s fitting the forest on CPU |
| Validation | 24/24 layouts with all expected detections |
| Test | 72 matched detections in 36 layouts, 0 false positives, 0 misses at IoU ≥ 0.50 |
| Depth localization on the test set | 2.21 mm median, 2.80 mm 95th percentile front-center error |
| Live ROS messages | Default, rearranged and missing-product cases passed. 2.80 mm maximum box-center error |
| Vision-driven MoveIt approach | cereal_box, 17 cm `tool0` standoff, 2.06 mm measured tool error, with return to start |
| Cell regression | 21 collision objects checked. All 5 motions passed. MoveIt rejected a blocked shelf goal. |

The held-out test covers the same simulated camera and catalog with unseen
layouts. The empty shelf appears once, in the test set. The measured errors
use the simulated camera and rigid, upright cartons.

- [Camera check](camera-check.json) and [RGB-D frame with projected reference pixels](camera-check.png).
- [Dataset manifest](dataset-manifest.json) and [training report](training-report.json).
- [Live ROS results](live-check.json) and [rearranged shelf detections](live-rearranged.png).
- [Vision-driven motion](vision-approach.json) and [cell regression](cell-regression.json).

The capture script regenerates the raw RGB, depth, and label files from the
manifest's seed and split counts. The runtime publishes product poses with
the known upright orientation. The motion here stops at a standoff distance
and validates that the camera provides a usable goal for MoveIt.
