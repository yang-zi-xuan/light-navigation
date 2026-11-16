from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = Path(get_package_share_directory("g1_body_odometry")) / "config" / "body_odometry.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=str(default_config)),
        Node(
            package="g1_body_odometry",
            executable="body_odometry_node",
            name="body_odometry",
            parameters=[LaunchConfiguration("params_file")],
            output="screen",
        ),
    ])
