#!/usr/bin/env bash
set -eo pipefail
export GZ_PARTITION=dase7503_final_navigation
python3 ensure_bringup.py --group localization
python3 ensure_bringup.py --group navigation &
navigation=$!
trap 'kill "$navigation" 2>/dev/null || true' EXIT
python3 navigate.py --initialize --goals ''
wait "$navigation"
trap - EXIT
if [[ "$1" == demo ]]; then
  exec python3 sim_rack_mission.py --simulate-qr --racks A,B,C,D
fi
