#!/usr/bin/env bash
set -euo pipefail
cd ~/cyberrunner_local_ws
source ~/micromamba/etc/profile.d/micromamba.sh
micromamba activate cyberrunner_ros
source "$CONDA_PREFIX/setup.bash"
source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_LOCALHOST_ONLY=0
ros2 topic list
