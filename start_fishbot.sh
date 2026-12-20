#!/usr/bin/env bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV CONDA_PREFIX
export PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/log/panel}"
mkdir -p "$ROS_LOG_DIR"
exec /usr/bin/python3 "$PWD/install/fishbot_bringup/lib/fishbot_bringup/panel"
