"""Resolve observation-time relative goals; creates no SDK publisher or control session."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="navigation_bridge", executable="relative_goal_bridge",
             name="relative_goal_bridge", output="screen"),
    ])
