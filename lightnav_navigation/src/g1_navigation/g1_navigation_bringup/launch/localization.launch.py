"""Point-LIO reads the existing MID-360 driver and publishes body odometry."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('point_lio_enhance'), 'config')
    body_config = os.path.join(get_package_share_directory('g1_body_odometry'),
                               'config', 'body_odometry.yaml')
    body_aid = LaunchConfiguration('body_aid')
    return LaunchDescription([
        DeclareLaunchArgument('body_aid', default_value='true'),
        Node(package='g1_body_odometry', executable='body_odometry_node', name='body_odometry',
             parameters=[body_config], condition=IfCondition(body_aid), output='screen'),
        DeclareLaunchArgument('lio_config', default_value=os.path.join(config, 'g1_lio.yaml')),
        Node(package='point_lio_enhance', executable='point_lio_enhance_node', name='point_lio_enhance',
             parameters=[LaunchConfiguration('lio_config'), os.path.join(config, 'lifecycle_restart.yaml'),
                         {'mapping.vel_en': ParameterValue(body_aid, value_type=bool)}],
             output='screen', on_exit=[EmitEvent(event=Shutdown(reason='Point-LIO exited'))]),
    ])
