#!/usr/bin/env bash
set -e
panel_dir="$(cd "$(dirname "$0")" && pwd)"
workspace="$panel_dir/../../ROS2_src/K7_ros2"
if [[ -f /opt/ros/jazzy/setup.bash && -f "$workspace/install/setup.bash" ]]; then
  source /opt/ros/jazzy/setup.bash
  source "$workspace/install/setup.bash"
elif [[ -z "${ROS_DISTRO:-}" && -f "$HOME/robotics-sim/envs/k7/activate.bash" ]]; then
  source "$HOME/robotics-sim/envs/k7/activate.bash"
fi
exec python3 "$panel_dir/server.py" "$@"
