#!/usr/bin/env bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH VIRTUAL_ENV CONDA_PREFIX
export PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=3
colcon build --parallel-workers 3
source install/setup.bash
export ROS_LOG_DIR="$PWD/log/check" PYTHONDONTWRITEBYTECODE=1
mkdir -p "$ROS_LOG_DIR"
ros2 launch fishbot_bringup tf.launch.py --show-args
ros2 launch fishbot_person association.launch.py --show-args
python3 src/fishbot_bringup/test/panel_smoke.py
./make_shortcut.sh
echo "启动控制台：$PWD/start_fishbot.sh"
