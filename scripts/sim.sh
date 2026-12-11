#!/usr/bin/env bash
set -Eeuo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$project_dir"

export WIPRO_UID=$(id -u)
export WIPRO_GID=$(id -g)
export WIPRO_DISPLAY=${DISPLAY:-:0}
mkdir -p .runtime/home artifacts/baseline
touch .runtime/xauthority
chmod 600 .runtime/xauthority
compose_args=(-p wipro-ur5e -f compose.yaml)
if [[ ${WIPRO_SCENE:-retail} == retail ]]; then
  compose_args+=(-f compose.cell.yaml)
fi
if [[ -d /dev/dri && ${WIPRO_SOFTWARE_GL:-0} != 1 ]]; then
  export WIPRO_SOFTWARE_GL=0
  for dri_node in /dev/dri/renderD*; do
    if [[ -c $dri_node ]]; then
      export WIPRO_RENDER_GID=$(stat -c '%g' "$dri_node")
      break
    fi
  done
  for dri_node in /dev/dri/card*; do
    if [[ -c $dri_node ]]; then
      export WIPRO_VIDEO_GID=$(stat -c '%g' "$dri_node")
      break
    fi
  done
  compose_args+=(-f compose.graphics.yaml)
else
  export WIPRO_SOFTWARE_GL=1
fi

compose() { docker compose "${compose_args[@]}" "$@"; }
inside() { compose exec -T simulation /usr/local/bin/wipro-entrypoint "$@"; }
scene_config=/workspace/ros2_ws/src/wipro_cell_bringup/config/cell.yaml
dataset=/workspace/.runtime/perception-data
model=/workspace/ros2_ws/src/wipro_perception/models/shelf_forest.xml.gz
prepare_gui() {
  if [[ -z ${DISPLAY:-} ]]; then
    echo "DISPLAY is unset. Start this from your graphical desktop session." >&2
    exit 1
  fi
  if ! command -v xauth >/dev/null; then
    echo "Install xauth on the host to share the X11 cookie with the container." >&2
    exit 1
  fi
  # Share this display's authorization cookie with the container.
  local cookie
  cookie=$(xauth nlist "$DISPLAY")
  if [[ -z $cookie ]]; then
    echo "No X11 authorization was found for DISPLAY=$DISPLAY." >&2
    exit 1
  fi
  printf '%s\n' "$cookie" | sed 's/^..../ffff/' | xauth -f .runtime/xauthority nmerge -
}

action=${1:-help}
if (( $# )); then shift; fi
case "$action" in
  build) compose build "$@" ;;
  up)
    prepare_gui
    compose build
    if [[ ${WIPRO_SCENE:-retail} == retail ]]; then
      compose run --rm --no-deps simulation bash -c 'cd /workspace/ros2_ws && colcon build --symlink-install --event-handlers console_direct+'
    fi
    # Launch files and configuration are bind-mounted; recreating makes edits
    # effective even when Compose's service definition has not changed.
    compose up -d --force-recreate "$@" ;;
  stop|down) compose down "$@" ;;
  logs) compose logs --tail 100 "$@" ;;
  status) compose ps "$@" ;;
  shell)
    if [[ -t 0 ]]; then
      compose exec simulation /usr/local/bin/wipro-entrypoint bash "$@"
    else
      inside bash "$@"
    fi ;;
  exec) inside "$@" ;;
  check)
    inside python3 /workspace/scripts/check_motion.py \
      --output /workspace/artifacts/baseline/motion-check.json "$@" ;;
  check-cell)
    inside ros2 run wipro_cell_bringup check_cell \
      --output /workspace/artifacts/cell/cell-check.json "$@" ;;
  check-orders)
    scenario=${1:-nominal}
    if (( $# )); then shift; fi
    inside ros2 run wipro_cell_bringup check_orders --scenario "$scenario" \
      --output "/workspace/artifacts/orders/$scenario.json" "$@" ;;
  check-camera)
    inside ros2 run wipro_perception check_camera --scene-config "$scene_config" \
      --output /workspace/artifacts/perception "$@" ;;
  collect-data)
    inside ros2 run wipro_perception collect_dataset --scene-config "$scene_config" \
      --output "$dataset" "$@" ;;
  train-detector)
    inside ros2 run wipro_perception train_detector --dataset "$dataset" --model "$model" \
      --report /workspace/artifacts/perception/training-report.json "$@" ;;
  check-perception)
    inside ros2 run wipro_perception check_perception --scene-config "$scene_config" \
      --output /workspace/artifacts/perception "$@" ;;
  check-vision-motion)
    inside ros2 run wipro_cell_bringup vision_approach \
      --output /workspace/artifacts/perception/vision-approach.json "$@" ;;
  focus)
    if [[ ${WIPRO_SCENE:-retail} == retail ]]; then
      camera_pose='pose: {position: {x: -1.0, y: -1.1, z: 1.15}, orientation: {x: -0.068, y: 0.185, z: 0.341, w: 0.919}}'
    else
      camera_pose='pose: {position: {x: 1.0, y: -1.0, z: 1.0}, orientation: {x: -0.13806283, y: 0.05718750, z: 0.91350536, w: 0.37838631}}'
    fi
    inside gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera \
      --reptype gz.msgs.Boolean --timeout 5000 \
      --req "$camera_pose" ;;
  versions)
    inside cat /opt/wipro-package-versions.tsv > artifacts/baseline/package-versions.tsv
    docker image inspect wipro-ur5e:jazzy --format '{{.Id}}' > artifacts/baseline/image-id.txt
    inside bash -c '
      cat /etc/os-release
      printenv ROS_DISTRO RMW_IMPLEMENTATION ROS_DOMAIN_ID
      ros2 pkg xml ur_simulation_gz -t version
      ros2 pkg xml moveit_ros_move_group -t version
      gz sim --versions
    ' > artifacts/baseline/runtime-versions.txt
    echo "Version records saved in artifacts/baseline/" ;;
  help|--help|-h)
    cat <<'EOF'
Usage: ./scripts/sim.sh <command>
  build        Build Ubuntu 24.04 / ROS 2 Jazzy image.
  up           Build the overlay and start the UR5e retail cell with MoveIt.
  logs -f      Follow launch logs (Ctrl+C leaves the simulation running).
  check        Plan and execute an outward motion and return; save evidence.
  check-cell   Verify shared collision geometry, rejection, and shelf/tray approaches.
  check-orders [nominal|shifted|split]  Verify grasp, transport, and release on a fresh cell.
  check-camera Verify image alignment, optical frame, and 3D reconstruction.
  collect-data Capture labeled layouts for detector training and evaluation.
  train-detector Fit the CPU detector and score the held-out layouts.
  check-perception Verify live ROS detections after moving or removing products.
  check-vision-motion Execute a standoff approach based on a live detection.
  focus        Move the Gazebo viewing camera closer to the robot.
  shell        Open a ROS-configured shell inside the container.
  exec CMD...  Run a command inside the ROS environment.
  versions     Record installed packages and image identity.
  stop         Stop this project's container.

Set WIPRO_SOFTWARE_GL=1 before 'up' for portable software rendering.
Set WIPRO_SCENE=baseline before 'up' to run the original empty world.
EOF
    ;;
  *) echo "Unknown action: $action" >&2; exit 2 ;;
esac
