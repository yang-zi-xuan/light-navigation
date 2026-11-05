"""G1 导航 MPC 观察入口，仅计算候选与轨迹显示。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """加载 G1 基础配置，再用 mpc_param.yaml 覆盖重复参数。"""
    share = get_package_share_directory("mpc_tracking")
    g1_config = os.path.join(share, "config", "g1_mpc.yaml")
    core_config = os.path.join(share, "config", "mpc_param.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=core_config),
        Node(
            package="mpc_tracking",
            executable="mpc_tracking",
            name="g1_mpc_tracking",
            output="screen",
            parameters=[g1_config, LaunchConfiguration("config_file")],
        ),
    ])
