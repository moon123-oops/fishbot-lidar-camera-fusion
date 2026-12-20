from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    stationary = ParameterValue(LaunchConfiguration('stationary'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('stationary', default_value='false',
                              description='Learn background ranges only when the base stays still.'),
        Node(package='lidar_camera_fusion', executable='projection_node'),
        Node(package='fishbot_person', executable='person_node'),
        Node(package='fishbot_person', executable='association_node',
             parameters=[{'stationary': stationary}]),
    ])
