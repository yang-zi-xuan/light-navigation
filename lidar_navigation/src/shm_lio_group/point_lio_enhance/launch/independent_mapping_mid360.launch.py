"""仅启动 G1 LIO，复用完整定位入口的同一份 G1 参数。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 完整定位入口同样从本包加载此配置，算法参数保持单一来源。
    config_file = os.path.join(
        get_package_share_directory("point_lio_enhance"), "config", "g1_lio.yaml"
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file", default_value=config_file, description="G1 LIO parameter file path"
        ),
        Node(
            package="point_lio_enhance",
            executable="point_lio_enhance_node",
            name="point_lio_enhance",
            parameters=[LaunchConfiguration("config_file")],
            output="both",
            sigterm_timeout="3",
            sigkill_timeout="2",
        ),
    ])
