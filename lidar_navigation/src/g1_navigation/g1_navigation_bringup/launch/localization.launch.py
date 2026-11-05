"""LIO 直接订阅 G1 现有传感器，时间与单位转换在定位进程内完成。"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lio_share = get_package_share_directory("point_lio_enhance")
    bringup_share = get_package_share_directory("g1_navigation_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("lio_config", default_value=os.path.join(lio_share, "config", "g1_lio.yaml"),
                              description="G1 LIO parameter file"),
        # This passive recorder has no control interfaces and is deliberately noncritical.
        Node(package="g1_navigation_bringup", executable="navigation_diagnostics.py",
             name="navigation_diagnostics", parameters=[os.path.join(
                 bringup_share, "config", "diagnostic_logging.yaml")], output="both"),
        Node(package="point_lio_enhance", executable="point_lio_enhance_node", name="point_lio_enhance",
             parameters=[LaunchConfiguration("lio_config"), os.path.join(lio_share, "config", "lifecycle_restart.yaml")], output="both",
             sigterm_timeout="3", sigkill_timeout="2",
             on_exit=[EmitEvent(event=Shutdown(reason="LIO process exited"))]),
    ])
