from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    default = Path(get_package_share_directory("g1_spatial_memory")) / "config" / "memory.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=str(default)),
        DeclareLaunchArgument("body", default_value="true"),
        DeclareLaunchArgument("web_bridge", default_value="true"),
        Node(package="g1_spatial_memory", executable="spatial_memory_node",
             name="spatial_memory", parameters=[LaunchConfiguration("params")], output="screen"),
        Node(package="g1_spatial_memory", executable="g1_body_model", output="screen",
             condition=IfCondition(LaunchConfiguration("body"))),
        Node(package="g1_spatial_memory", executable="spatial_scene_bridge", output="screen",
             condition=IfCondition(LaunchConfiguration("web_bridge"))),
    ])
