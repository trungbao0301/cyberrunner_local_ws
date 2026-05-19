#!/usr/bin/env bash
set -euo pipefail
cd ~/cyberrunner_local_ws
source ~/micromamba/etc/profile.d/micromamba.sh
micromamba activate cyberrunner_ros
source "$CONDA_PREFIX/setup.bash"
source install/setup.bash

# GPU 2 looked mostly free when checked. Change if needed after nvidia-smi.
export CUDA_VISIBLE_DEVICES=${CUDA_VISIBLE_DEVICES:-2}
export CYBERRUNNER_JAX_PLATFORM=gpu
export CYBERRUNNER_JAX_PRECISION=float16
export CYBERRUNNER_MODEL_SIZE=large

# Must match the robot PC. Default is 0 unless you set another value on both machines.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_LOCALHOST_ONLY=0

ros2 run cyberrunner_dreamer train
