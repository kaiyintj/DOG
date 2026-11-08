#!/usr/bin/env bash
# One simulation recording followed by the existing six-method offline comparison.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11357
export HF_HOME=/home/yk/ws/.cache/huggingface
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
export PYTHONDONTWRITEBYTECODE=1
cd /home/yk/ws/src/semantic_mapping
exec python3 -u scripts/run_quality_comparison.py "$@"
