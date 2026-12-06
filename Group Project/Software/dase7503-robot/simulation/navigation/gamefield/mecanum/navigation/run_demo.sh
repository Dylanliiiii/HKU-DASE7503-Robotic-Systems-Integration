#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=dase7503_field
echo 'Run this after starting a fresh simulation, with the robot in the blue region facing inward.'
python3 ensure_bringup.py --group localization
# Initial pose must reach AMCL while the navigation manager is activating its
# global costmap. Waiting for navigation first would deadlock that transform.
python3 ensure_bringup.py --group navigation & guard_pid=$!
python3 navigate.py --initialize --goals ""
wait "$guard_pid"
python3 sim_rack_mission.py --simulate-qr --racks A,B,C,D
