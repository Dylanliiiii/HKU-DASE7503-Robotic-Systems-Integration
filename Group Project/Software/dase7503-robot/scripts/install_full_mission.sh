#!/usr/bin/env bash
# Install ABCD software into its own overlay; no firmware upload or service restart.
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
full_workspace=${DASE_FULL_WORKSPACE:-"$HOME/dase7503_full_mission"}
source /opt/ros/jazzy/setup.bash
source "$HOME/dase7503_lab_20261124/install/setup.bash"
source "$HOME/camera_ws/install/local_setup.bash"
mkdir -p "$full_workspace/installations"
# Keep every symlink-install tied to one source release; never rebuild the D overlay.
full_build=$(mktemp -d "$full_workspace/installations/build-XXXXXXXX")
colcon --log-base "$full_build/log" build \
  --build-base "$full_build/build" --install-base "$full_build/install" \
  --base-paths "$repo/ros_ws/src/robot_interfaces" "$repo/ros_ws/src/camera_scan" \
    "$repo/ros_ws/src/robot_bringup" "$repo/ros_ws/src/decision" \
    "$repo/navigation/dase7503_nav" "$repo/ros_ws/src/dase7503_chassis_bridge" \
  --packages-select robot_interfaces camera_scan robot_bringup decision dase7503_nav dase7503_chassis_bridge \
  --allow-overriding robot_interfaces camera_scan robot_bringup decision dase7503_nav dase7503_chassis_bridge \
  --symlink-install --event-handlers console_direct+
source "$full_build/install/local_setup.bash"
python3 - <<'PY'
from decision import mission, cargo_support
from camera_scan.decoder import QrDecoder
from robot_interfaces.msg import QrObservation
from dase7503_chassis_bridge.protocol import encode_velocity
assert encode_velocity(.35, 0, 0, 5)[0] == (350, 0, 0)
assert encode_velocity(0, 0, 1.2, 5)[0] == (0, 0, 1200)
assert encode_velocity(.7, 0, 0, 5)[0] == (700, 0, 0)
assert encode_velocity(0, 0, 1.6, 5)[0] == (0, 0, 1600)
QrDecoder()
print('完整流程 ROS 模块与离线二维码模型已加载。')
PY
ln -sfn "$full_build/install" "$full_workspace/install"
echo "完整流程已安装。下一步: $repo/scripts/full_mission.sh prepare"
