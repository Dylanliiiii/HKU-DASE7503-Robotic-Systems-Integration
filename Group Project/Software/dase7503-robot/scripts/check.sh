#!/usr/bin/env bash
set -eo pipefail
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
python3 "$repo/scripts/test_device.py"
python3 -m unittest discover -s "$repo/firmware/test" -p "test_*.py"
python3 -m unittest discover -s "$repo/tools/keyboard_teleop/tests" -p "test_*.py"
source /opt/ros/jazzy/setup.bash
cd "$repo/ros_ws"
colcon build --base-paths src ../navigation/dase7503_nav --event-handlers console_direct+
colcon test --base-paths src ../navigation/dase7503_nav --return-code-on-test-failure --event-handlers console_direct+
colcon test-result --verbose
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-74}
python3 "$repo/scripts/test_preview.py"
python3 "$repo/scripts/test_qr_comparison.py"
# This script owns and cleans up its own launch process group.
setsid ros2 launch robot_bringup mock.launch.py > /tmp/dase7503-ci-launch-$$.log 2>&1 &
launch_pid=$!
trap 'kill -INT -- -"$launch_pid" 2>/dev/null || true; wait "$launch_pid" 2>/dev/null || true' EXIT
python3 "$repo/scripts/healthcheck.py"

python3 "$repo/scripts/image_smoke.py"

# Isolated generated-QR/PTY rehearsals exercise the real mission and bridge nodes.
rehearsal_root=$(mktemp -d /tmp/dase7503-rehearsal.XXXXXX)
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/complete"
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/scan-return-discovery" --navigation-only --discover-qr
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/operator-scan-return" --navigation-only --operator-control --discover-qr --drop-scan-once
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/complete-discovery" --discover-qr
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/abort" --fail-nav
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/abort-loaded" --fail-nav-after-lift
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/recover-wheels" --drop-wheels-once
env ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 "$repo/scripts/rehearse_mission.py" "$rehearsal_root/recover-scan-delayed-qr" --drop-scan-once --qr-delay 28
