from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = Path(get_package_share_directory('fishbot_bringup')) / 'launch'
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_dir / 'urdf2tf.launch.py'))),
        Node(package='fishbot_bringup', executable='odom2tf', output='screen'),
    ])
