#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'Run this in Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. See README.md.' >&2
  exit 1
fi
# This demonstration controls a simulated car. Keep it apart from camera and
# hardware domains 74/75; these variables apply only to this process and children.
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=dase7503_final_navigation
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
runtime=$(python3 prepare_runtime.py)
echo "Simulation copy: $runtime"
echo 'SIMULATION ONLY: QR input and alignment are simulated. The joint moves the platform and contacts support the rack.'
cd "$runtime/mecanum/navigation"
exec bash run_comparison_trial.sh optimized
