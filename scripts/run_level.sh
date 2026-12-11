#!/usr/bin/env bash
# Runs a level's node in the builder-ros env, from any shell (a system-ROS one included):
#
#   builder_ros/scripts/run_level.sh 0 [--hand-only | --arm-only]    Level 0 demo
#
# builder_level0 must be up first: ros2 launch builder_level0 level0.launch.py (in a system-ROS shell).
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
level=${1:?which level: 0}
shift
source "$here/scripts/clean_env.sh"
eval "$(conda shell.bash hook)"
set +u  # conda's and ROS's activation scripts read unset variables
conda activate builder-ros
source "$here/.conda/install/local_setup.bash"
set -u
exec "builder-level$level" "$@"
