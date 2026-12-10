# UR5e vision-guided pick-and-place

Wipro robotics assignment. The first implementation milestone is the official
UR5e Gazebo simulation with MoveIt 2 planning and verified trajectory execution.
The shelf, camera, learned perception, gripper, and order orchestration follow
this baseline; the current empty-world demonstration does not implement them.

## Environment

- Host: Linux with Docker Engine and Docker Compose; tested host details and
  results are recorded in `artifacts/baseline/` after verification.
- Container: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2.
- Robot: official Universal Robots `ur_simulation_gz`, `ur_description`, and
  `ur_moveit_config` binary packages, with `ur_type:=ur5e`.
- Graphics: X11 or XWayland. The launcher uses Mesa/DRI when `/dev/dri` exists;
  software rendering is available. An NVIDIA container runtime is not required.

## Start

On an Ubuntu host that does not yet have Docker, run this once **from a normal
desktop terminal**, as your regular user:

```bash
bash scripts/install-docker.sh
```

The installer follows Docker's official Ubuntu repository procedure, waits for
other APT activity, starts Docker, and adds your user to the Docker group. It
also grants your user access to the current Docker socket so an already-open
Codex session can continue without logging out. After a Docker restart, a new
login may be needed for the group membership to take effect.

From the repository root:

```bash
./scripts/sim.sh build
./scripts/sim.sh up
./scripts/sim.sh status
./scripts/sim.sh logs -f
```

Gazebo and RViz should open on your desktop. `Ctrl+C` in the log viewer leaves
the simulation running. The entrypoint runs the official command:

```bash
ros2 launch ur_simulation_gz ur_sim_moveit.launch.py \
  ur_type:=ur5e launch_servo:=false \
  description_file:=/workspace/config/ur5e.urdf.xacro
```

The launcher copies the current display's X11 authorization into an ignored
runtime file. It does not require disabling X11 access control with `xhost +`.
The container uses the host UID/GID to preserve ownership of repository files.

`config/ur5e.urdf.xacro` is a small wrapper around the official robot description.
It makes the URDF robot name `ur5e` agree with the official Jazzy MoveIt SRDF.
The stock launch otherwise names the URDF `ur` and emits a semantic-name mismatch.
Robot links, inertial data, meshes, joints, and control configuration remain
provided by the official packages.

## Verify planning and execution

Once the launch has initialized:

```bash
./scripts/sim.sh check
./scripts/sim.sh focus
./scripts/sim.sh versions
```

The check uses ROS interfaces rather than clicking RViz:

1. Wait for all six measured joint states and active controllers.
2. Verify the URDF uses `gz_ros2_control/GazeboSimSystem`, rather than fake hardware.
3. Request an OMPL plan from MoveIt's `/plan_kinematic_path` service.
4. Execute the returned trajectory through `/execute_trajectory`.
5. Confirm `/joint_states` actually changes and reaches the target within
   0.03 rad (about 1.7 degrees).
6. Plan and execute a return to the starting configuration.

This check is intended for the empty baseline world. It bends the elbow and
rotates the base at 15% velocity/acceleration scaling. Reassess these targets
when adding the shelf or changing the robot mounting.

Evidence is saved to `artifacts/baseline/motion-check.json`; installed package
versions, the image ID, and runtime versions are recorded alongside it.
The ROS base image is pinned by digest. The build captures exact installed package versions, but subsequent
builds can resolve newer APT packages unless the same built image is reused.

## Work inside the container

```bash
./scripts/sim.sh shell
./scripts/sim.sh exec ros2 node list
./scripts/sim.sh exec ros2 control list_controllers
./scripts/sim.sh exec ros2 topic hz /joint_states
./scripts/sim.sh exec glxinfo -B
```

`/workspace` is a bind mount of this repository. Future ROS packages belong in
`ros2_ws/src`; build them with `colcon build --symlink-install` from
`/workspace/ros2_ws`. The entrypoint sources that overlay when it exists.
Runtime settings, ROS logs, GUI configuration, and X11 authorization live in
`.runtime/`, which is excluded from Git and image builds.

Stop the simulation with:

```bash
./scripts/sim.sh stop
```

## Graphics fallback

If the host has no compatible DRI device or Gazebo reports rendering errors:

```bash
./scripts/sim.sh stop
WIPRO_SOFTWARE_GL=1 ./scripts/sim.sh up
```

Software rendering is slower, but preserves the same robot and ROS interfaces.
Other operating systems and remote displays need their own GUI configuration;
the image alone does not automatically configure a display server.

## Expected messages in the empty baseline

MoveIt can report that no 3D sensor plugin is configured for OctoMap updates,
and RViz can report that `/recognize_objects` is unavailable. The baseline has
no perception stack yet. These optional sensing interfaces are not required for
the measured planning/execution check; they do not demonstrate camera readiness.
The later camera/perception milestone must be verified separately.

## Concepts and upstream references

Read `docs/baseline-concepts.md` for the planning/control data flow, joint versus
Cartesian goals, simulation time, and an interview explanation.

- [UR Gazebo simulation](https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation/tree/jazzy)
- [UR ROS 2 driver and MoveIt configuration](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/jazzy)
- [UR simulation documentation](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_simulation_gz/ur_simulation_gz/doc/index.html)
- [ROS/Gazebo version compatibility](https://gazebosim.org/docs/harmonic/ros_installation/)
- [Docker on Ubuntu](https://docs.docker.com/engine/install/ubuntu/)

