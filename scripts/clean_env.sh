# Sourced by the other scripts: drops anything the system's ROS 2 (/opt/ros/humble, kuka_ws) put in this shell, so
# the RoboStack env's Python 3.12 never loads the system's Python 3.10 packages or libraries. Keeps the DDS settings
# both sides share (ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY, RMW_IMPLEMENTATION).
for var in PYTHONPATH AMENT_PREFIX_PATH AMENT_CURRENT_PREFIX COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH \
           ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_PACKAGE_PATH ROS_ETC_DIR ROS_ROOT; do
  unset "$var"
done
PATH=$(printf '%s' "$PATH" | tr ':' '\n' | grep -v -e '^/opt/ros/' -e 'ros_workspaces' | paste -sd: -)
export PATH
