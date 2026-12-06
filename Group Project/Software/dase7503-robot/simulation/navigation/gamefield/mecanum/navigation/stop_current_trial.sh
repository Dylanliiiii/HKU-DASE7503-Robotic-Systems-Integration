#!/bin/bash
set -eu
cd "$(dirname "$0")"
if [[ ! -f results/current_trial.pid ]]; then echo 'No recorded trial is running.'; exit 0; fi
pid=$(cat results/current_trial.pid)
if [[ ! "$pid" =~ ^[0-9]+$ ]]; then echo 'Invalid trial PID; nothing stopped.'; exit 1; fi
if [[ ! -d /proc/$pid ]]; then echo 'The recorded trial has already exited.'; exit 0; fi
if [[ "$(readlink -f /proc/$pid/cwd)" != "$PWD" ]] ||
   ! tr '\0' ' ' < /proc/$pid/cmdline | grep 'bash run_comparison_trial.sh' >/dev/null; then
  echo 'PID does not belong to this experiment. Nothing stopped.'; exit 1
fi
kill -TERM "$pid"
echo 'Stopping this trial and its owned navigation/simulator processes.'
