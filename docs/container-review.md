# Review the published container

[Public image on Docker Hub](https://hub.docker.com/r/astbruh/ur5e-retail-pick-and-place)

The `linux/amd64` image includes Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic,
MoveIt, all three project packages, and the trained product detector.
The source is at `/opt/wipro/ros2_ws/src`. The image uses Mesa software
rendering by default.

Use an x86-64 Linux desktop with Docker Engine and X11 or XWayland.
The GUI launcher also requires the host's `xauth` command.

```bash
docker pull astbruh/ur5e-retail-pick-and-place:review
docker run --rm --entrypoint cat astbruh/ur5e-retail-pick-and-place:review \
  /opt/wipro/run-review.sh > run-review.sh
bash run-review.sh
```

Gazebo and RViz open on the desktop. The launcher shares the current display's
authorization cookie and creates the container `wipro-ur5e-review`.
Keep that terminal running while reviewing the cell.

In a second terminal, wait for readiness and send a three-product order:

```bash
docker exec wipro-ur5e-review /usr/local/bin/wipro-entrypoint ros2 topic echo \
  /cell/orders_ready std_msgs/msg/Bool --qos-durability transient_local \
  --filter 'm.data' --once --timeout 90
docker exec wipro-ur5e-review /usr/local/bin/wipro-entrypoint ros2 topic pub \
  --once /order std_msgs/msg/String \
  '{data: "{\"order_id\":\"peer-review\",\"items\":[\"cereal_box\",\"tea_box\",\"juice_carton\"]}"}'
```

Watch progress in the launch terminal or use:

```bash
docker exec wipro-ur5e-review /usr/local/bin/wipro-entrypoint ros2 topic echo /order_status
```

To inspect the code or run a configured ROS shell:

```bash
docker exec -it wipro-ur5e-review /usr/local/bin/wipro-entrypoint bash
```

The packages and trained model are installed under
`/opt/wipro/ros2_ws/install`. Restart the container to restock the shelf and
clear tray occupancy. Run `docker stop wipro-ur5e-review` from another terminal
to end the session. The launcher removes the stopped container and its
temporary display cookie.

The application image is several GB. ROS and Gazebo execute in the container,
with the desktop display provided by the host. Docker Desktop on Windows and
macOS needs a separately configured Linux display. This launcher is tested on
Linux.

For a specific published source revision, use the image's
`sha-<full-commit-SHA>` tag and set `WIPRO_REVIEW_IMAGE` to that image reference
when running the launcher. The `review` tag identifies the latest published
review build.

To publish a new revision from the source repository, authenticate with Docker
Hub, build the `review` target, and push the resulting tags:

```bash
revision=$(git rev-parse HEAD)
docker build --target review --build-arg VCS_REF="$revision" \
  -t "astbruh/ur5e-retail-pick-and-place:sha-$revision" \
  -t astbruh/ur5e-retail-pick-and-place:review .
docker push "astbruh/ur5e-retail-pick-and-place:sha-$revision"
docker push astbruh/ur5e-retail-pick-and-place:review
```
