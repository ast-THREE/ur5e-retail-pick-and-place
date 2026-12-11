# Retail cell commissioning results

Checked at 2026-12-10T14:42:37.597449+00:00.

- Scene: official UR5e + custom two-level shelf, three dynamic products, and placement tray.
- Shared definition: `ros2_ws/src/wipro_cell_bringup/config/cell.yaml`.
- All 19 MoveIt collision objects matched the configuration at this stage, before the camera stand and housing were added. The later [regression](../perception/cell-regression.json) checks 21 objects.
- Products settled within 0.001 mm of nominal shelf support positions and remained there after the arm sequence.
- Deliberately invalid goal produced shelf contacts; planning rejected it. It was never executed.
- All 5 motions executed successfully, including return to start.
- 471 returned/interpolated joint configurations were collision-checked before execution.

| Approach | Position error (mm) | Orientation error (degrees) | Execution wall time (s) |
|---|---:|---:|---:|
| cereal_approach | 1.205 | 0.106 | 7.856 |
| tea_approach | 2.591 | 0.348 | 3.054 |
| juice_approach | 0.857 | 0.240 | 3.254 |
| tray_approach | 1.524 | 0.068 | 5.758 |

`cell-check.json` contains full targets, measured joints, FK pose errors, negative-test contacts, and timing.
`gazebo.png` and `rviz.png` show the two environment representations. `approaches.mp4` records the commissioning sequence.

This run uses known tool targets to commission shelf reachability and checks
collisions at sampled joint states. See the [order results](../orders/README.md)
for camera-guided grasping, transport, and release.
