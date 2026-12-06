#!/usr/bin/env bash
# Run beside the camera/Foxglove stack (ROS domain 75 on the live car).
set -e
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=75
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec python3 -u "$(dirname "$0")/teleop_keys_node.py"
