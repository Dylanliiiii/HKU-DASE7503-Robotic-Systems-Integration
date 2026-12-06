#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=${GZ_PARTITION:-dase7503_final_navigation}
export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
if gz service -l | grep -q '^/world/game_field/create$'; then
  echo 'The competition simulator is already running. Close its Gazebo window before starting a fresh demonstration.'
  exit 1
fi
mkdir -p results
if [[ "${TRIAL_HEADLESS:-0}" == 1 ]]; then
  view_flags=(-s)
  if [[ -z "${DISPLAY:-}" ]]; then
    view_flags+=(--headless-rendering)
  fi
else
  view_flags=(--gui-config "$PWD/../../field_view.config")
fi
gz sim -r "${view_flags[@]}" "$PWD/mission_world_audit.sdf" >results/gazebo.log 2>&1 &
world_pid=$!
cleanup() {
  kill -TERM "$world_pid" 2>/dev/null || true
}
trap cleanup EXIT
ready=0
for attempt in $(seq 1 30); do
  if gz service -l | grep -q '^/world/game_field/create$'; then ready=1; break; fi
  sleep 1
done
if [ "$ready" != 1 ]; then echo 'Gazebo did not become ready. See results/gazebo.log.'; exit 1; fi
ros2 run ros_gz_sim create -world game_field -name mycar -file "$PWD/mission_robot.urdf" -x 2.70 -y 1.00 -z .0345 -Y -2.185459278717
ros2 launch "$PWD/mission.launch.py"
