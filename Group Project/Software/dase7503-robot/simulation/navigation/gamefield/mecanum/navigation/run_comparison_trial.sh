#!/bin/bash
# One owned process group per experiment. The original version is untouched.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
set -u
export GZ_PARTITION=dase7503_field
# Local to this experiment; bypass stale Fast DDS shared-memory channels
# left by previous simulator processes. Does not edit shell or ROS defaults.
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# Scoped to this new simulation copy; the default ROS middleware is untouched.
# Fast DDS lifecycle replies repeatedly timed out before the mission began.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
strategy="${1:-optimized}"
if [[ "$strategy" != optimized && "$strategy" != baseline ]]; then
  echo 'Usage: bash run_comparison_trial.sh [optimized|baseline]'; exit 2
fi
if gz service -l | grep '^/world/game_field/create$' >/dev/null; then
  echo 'Close the current simulation before starting a fresh trial.'; exit 1
fi
out="results/${strategy}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$out"
printf '%s\n' "$$" > results/current_trial.pid
stack_pid='';recorder_pid='';mission_pid=''
cleanup() {
  if [[ -n "$mission_pid" ]]; then kill -TERM "$mission_pid" 2>/dev/null || true; wait "$mission_pid" 2>/dev/null || true; fi
  if [[ -n "$stack_pid" ]]; then kill -TERM "$stack_pid" 2>/dev/null || true; wait "$stack_pid" 2>/dev/null || true; fi
  if [[ -n "$recorder_pid" ]]; then kill -TERM "$recorder_pid" 2>/dev/null || true; wait "$recorder_pid" 2>/dev/null || true; fi
  if [[ -f results/current_trial.pid ]] && [[ "$(cat results/current_trial.pid)" == "$$" ]]; then
    rm -- results/current_trial.pid
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
python3 record_trial.py "$out" >"$out/recorder.log" 2>&1 & recorder_pid=$!
python3 managed_session.py bash start_simulation.sh >"$out/stack.log" 2>&1 & stack_pid=$!
sleep 7
MISSION_ROUTE="$strategy" python3 managed_session.py bash run_demo.sh >"$out/mission.log" 2>&1 & mission_pid=$!
echo "Running $strategy; logs: $PWD/$out"
if ! wait "$mission_pid"; then echo 'Trial failed; inspect mission.log and stack.log.'; exit 1; fi
mission_pid=''
wait "$recorder_pid"; recorder_pid=''
python3 analyze_trial.py "$out"
python3 analyze_photo.py "$out"
echo 'Finished. Results have been recorded.'
if [[ ${TRIAL_BATCH:-0} == 1 ]]; then exit 0; fi
while kill -0 "$stack_pid" 2>/dev/null; do sleep 1; done
