#!/usr/bin/env bash
# Run after opening the Foxglove layout. Ctrl+C stops this run and its children.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [[ $# -lt 1 || $# -gt 4 ]]; then
  echo '用法: bash start-dashboard.sh 仿真源码目录 [manual|demo] [监听地址] [端口]' >&2
  exit 2
fi
source_dir=$(realpath "$1")
mode=${2:-manual}
address=${3:-127.0.0.1}
port=${4:-8765}
[[ "$mode" == manual || "$mode" == demo ]] || { echo '请选择 manual 或 demo。' >&2; exit 2; }
source /opt/ros/jazzy/setup.bash
if ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
  echo '未找到 Foxglove Bridge。请在 Ubuntu 安装 ros-jazzy-foxglove-bridge。' >&2
  exit 1
fi

export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export TRIAL_HEADLESS=1 LIBGL_ALWAYS_SOFTWARE=1
export GZ_PARTITION=dase7503_final_navigation
if gz service -l | grep -q '^/world/game_field/create$'; then
  echo '已有仿真在运行，请先结束当前运行。' >&2
  exit 1
fi
runtime=$(python3 "$source_dir/prepare_runtime.py" --output-parent "${DASE_DASHBOARD_RUNS:-$HOME/DASE7503/dashboard_runs}")
python3 "$here/configure_runtime.py" "$runtime" "$mode" "$address" "$port"
nav="$runtime/mecanum/navigation"
cd "$nav"
mkdir -p results
log_dir="$nav/results"
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
start() {
  local log=$1
  shift
  python3 managed_session.py "$@" >"$log_dir/$log.log" 2>&1 &
  pids+=("$!")
}

start gazebo-stack bash start_simulation.sh
start dashboard python3 "$here/dashboard_ros.py" "$mode"
start scene python3 "$here/gazebo_view.py" "$runtime/mecanum/final_car_mesh"
start foxglove ros2 run foxglove_bridge foxglove_bridge --ros-args --params-file "${runtime%/gamefield}/foxglove.yaml"
echo "Foxglove: ws://$address:$port · $mode"
echo "日志目录: $log_dir"
sleep 7
start mission bash "$here/run-mission.sh" "$mode"
mission_pid=${pids[-1]}
wait "$mission_pid"
if [[ "$mode" == manual ]]; then
  echo '定位已就绪，可以在 Foxglove 遥控。'
else
  echo 'A/B/C/D 四架搬运仿真已完成，可以继续查看最终状态。'
fi
# The map, final pose, camera status and diagnostics stay visible after the mission.
wait -n "${pids[0]}" "${pids[1]}" "${pids[2]}" "${pids[3]}"
