#!/usr/bin/env bash
# Creates (or updates) the builder-ros conda env, builds builder_msgs into it, and installs builder and builder_nodes.
#
#   builder_ros/scripts/setup_env.sh [--update]    --update: re-solve an existing env after editing env/builder-ros.yml
#
# builder_msgs is built a second time, for the system's Humble, by kuka_ws's colcon build (src/builder_ros is a
# symlink to this repo; builder_nodes has a COLCON_IGNORE).
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
source "$here/scripts/clean_env.sh"
eval "$(conda shell.bash hook)"
if conda env list | grep -q '^builder-ros '; then
  if [ "${1:-}" = "--update" ]; then conda env update -n builder-ros -f "$here/env/builder-ros.yml"; fi
else
  conda env create -f "$here/env/builder-ros.yml"
fi
set +u  # conda's and ROS's activation scripts read unset variables
conda activate builder-ros
cd "$here"
colcon build --base-paths builder_msgs --build-base .conda/build --install-base .conda/install --event-handlers console_direct-
pip install -e "$here/../builder" -e "$here/builder_nodes"
source .conda/install/local_setup.bash
set -u
python -c "import rclpy, builder_msgs.msg, builder, builder_nodes.platform; print('builder-ros env ready')"
