#!/usr/bin/env bash
set -Eeuo pipefail

image=${WIPRO_REVIEW_IMAGE:-ghcr.io/ast-three/ur5e-retail-pick-and-place:review}
container=${WIPRO_REVIEW_CONTAINER:-wipro-ur5e-review}
if [[ -z ${DISPLAY:-} ]]; then
  echo "Start this launcher from a Linux desktop terminal with DISPLAY set." >&2
  exit 1
fi
if ! command -v xauth >/dev/null; then
  echo "Install xauth on the Linux host before launching the review image." >&2
  exit 1
fi
auth_file=$(mktemp)
trap 'rm -f "$auth_file"' EXIT
cookie=$(xauth nlist "$DISPLAY")
if [[ -z $cookie ]]; then
  echo "The desktop has no X11 authorization for DISPLAY=$DISPLAY." >&2
  exit 1
fi
printf '%s\n' "$cookie" | sed 's/^..../ffff/' | xauth -f "$auth_file" nmerge -
docker run --rm --init --name "$container" \
  --user "$(id -u):$(id -g)" --network host --shm-size 1g \
  --env DISPLAY --env XAUTHORITY=/tmp/wipro-review.xauth \
  --env HOME=/tmp/wipro-review-home \
  --env ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-58}" \
  --env GZ_PARTITION="wipro-review-$(id -u)" \
  --env LIBGL_ALWAYS_SOFTWARE=1 \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:ro \
  --volume "$auth_file:/tmp/wipro-review.xauth:ro" \
  "$image" "$@"
