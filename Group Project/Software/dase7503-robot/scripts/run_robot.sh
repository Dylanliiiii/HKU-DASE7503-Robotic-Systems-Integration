#!/usr/bin/env bash
set -eo pipefail
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash
source "$repo/ros_ws/install/setup.bash"
exec ros2 launch robot_bringup mock.launch.py
