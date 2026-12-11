#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
if [[ -f /opt/wipro/ros2_ws/install/setup.bash ]]; then
  source /opt/wipro/ros2_ws/install/setup.bash
fi
if [[ -f /workspace/ros2_ws/install/setup.bash ]]; then
  source /workspace/ros2_ws/install/setup.bash
fi
exec "$@"

