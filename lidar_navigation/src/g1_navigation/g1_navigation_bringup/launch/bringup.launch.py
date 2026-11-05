"""G1 定位、旧规划链、前向轨迹控制和可选 SDK 桥统一入口。"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("g1_navigation_bringup")
    bridge_share = get_package_share_directory("navigation_bridge")
    return LaunchDescription([
        DeclareLaunchArgument("navigation", default_value="true", description="Run planner and controller"),
        DeclareLaunchArgument("navigation_backend", default_value="classic", description="classic or legacy"),
        DeclareLaunchArgument(
            "navigation_bridge", default_value="false",
            description="Start the explicit controller to Longan command bridge"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "localization.launch.py"))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "navigation.launch.py")),
                                 condition=IfCondition(LaunchConfiguration("navigation"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bridge_share, "launch", "navigation_bridge.launch.py")),
            condition=IfCondition(LaunchConfiguration("navigation_bridge"))),
    ])
