# Verified UR5e baseline

Checked at 2026-12-10T13:47:55.906068+00:00.

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, MoveIt 2.12.4.
- Official UR Gazebo simulation package 2.6.0; UR driver/MoveIt configuration 3.10.0.
- Hardware renderer: AMD Radeon 780M, OpenGL 4.6, Mesa 25.2.8.
- Both joint-state broadcaster and scaled joint trajectory controller active.
- Two MoveIt plans executed successfully: outward motion and return.
- Each trajectory contained 18 points.
- Maximum observed target joint error: 0.004632 rad (0.265 degrees).
- Measured feedback samples during the check: 1798.
- The robot uses `gz_ros2_control/GazeboSimSystem`; this is not a fake-hardware RViz-only demonstration.

See `motion-check.json` for full targets, measured states, planning/execution
results, and timing. See `package-versions.tsv`, `runtime-versions.txt`, and
`image-id.txt` for environment records. Screenshots are in `gazebo.png` and
`rviz.png`.

The baseline world is empty. Shelf geometry, item collision handling, camera
streams, trained perception, gripper behavior, and `/order` orchestration remain
separate assignment milestones. These measurements do not establish their success.
