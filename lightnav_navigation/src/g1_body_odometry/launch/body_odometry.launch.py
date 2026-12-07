from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = Path(get_package_share_directory("g1_body_odometry")) / "config" / "body_odometry.yaml"
    geometry = Path(get_package_share_directory("point_lio_enhance")) / "config" / "g1_lio.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=str(default_config)),
        DeclareLaunchArgument("geometry_file", default_value=str(geometry)),
        Node(
            package="g1_body_odometry",
            executable="body_odometry_node",
            name="body_odometry",
            parameters=[LaunchConfiguration("geometry_file"), LaunchConfiguration("params_file")],
            output="screen",
            on_exit=[EmitEvent(event=Shutdown(reason="Body odometry exited"))],
        ),
    ])
