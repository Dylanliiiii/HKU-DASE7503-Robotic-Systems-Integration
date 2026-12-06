#!/usr/bin/env bash
# Installation only: no process restart and no motion.
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
field_workspace=${DASE_FIELD_WORKSPACE:-"$HOME/dase7503_operator"}
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install/local_setup.bash"
source "$HOME/dase7503_lab_20261124/install/setup.bash"
mkdir -p "$field_workspace"
cd "$field_workspace"
# --symlink-install keeps absolute links to the release it was built from. The
# source symlink moves to a new release on every deploy, so stale install links
# would otherwise keep the old launch/config alive. Rebuild the three packages.
rm -rf "$field_workspace/build" "$field_workspace/install"
colcon build --base-paths "$repo/ros_ws/src/decision" "$repo/navigation/dase7503_nav" \
  "$repo/ros_ws/src/dase7503_chassis_bridge" \
  --packages-select decision dase7503_nav dase7503_chassis_bridge \
  --allow-overriding decision dase7503_nav dase7503_chassis_bridge \
  --symlink-install --event-handlers console_direct+
source "$field_workspace/install/local_setup.bash"
python3 -c 'from decision import mission, cargo_support; from dase7503_chassis_bridge.protocol import encode_velocity; assert encode_velocity(.35, 0, 0, 5)[0] == (350, 0, 0); assert encode_velocity(0, 0, 1.2, 5)[0] == (0, 0, 1200)'
echo "安装完成。准备: $repo/scripts/field_test.sh prepare"
