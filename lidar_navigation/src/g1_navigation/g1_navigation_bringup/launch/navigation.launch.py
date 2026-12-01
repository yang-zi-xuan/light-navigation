"""加载 G1 地图、旧 ESDF/JPS/GCOPTER 规划和前向轨迹控制。"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, EmitEvent, RegisterEventHandler, OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def _critical_process_exited(event, context):
    # Includes the optional legacy MPC launch; map consumers stop together.
    # Passive diagnostic failures must never terminate navigation.
    if getattr(event.action, "node_name", "").rsplit("/", 1)[-1] == "navigation_diagnostics":
        return []
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason="Navigation process exited, code " + str(event.returncode)))]


def _navigation_nodes(context):
    """Select one controller for the original MINCO planning chain."""
    backend = LaunchConfiguration("navigation_backend").perform(context)
    codex = LaunchConfiguration("codex_adapter").perform(context).lower() == "true"
    if codex and backend != "classic":
        raise ValueError("codex_adapter requires classic backend")
    # Both native and Codex requests execute through the same upstream queue.
    queue_enabled = backend == "classic"
    share = get_package_share_directory("g1_navigation_bringup")
    mpc_share = get_package_share_directory("mpc_tracking")
    planner = Node(package="gcopter", executable="global_planning", name="g1_gcopter",
                   parameters=[os.path.join(share, "config", "gcopter_param.yaml"),
                               {"queue.enabled": queue_enabled}], output="both")
    relative = Node(package="navigation_bridge", executable="relative_goal_bridge", name="relative_goal_bridge",
                    parameters=[{"relative_goal.output_observation_stamp": queue_enabled}], output="both")
    if backend == "legacy":
        return [relative, planner,
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                mpc_share, "launch", "mpc_tracking_launch.py")),
                condition=IfCondition(LaunchConfiguration("mpc"))),
        ]
    if backend != "classic":
        raise ValueError("navigation_backend must be classic or legacy")
    # The operator's start entry names the locomotion controller; its speed
    # limits bound what the tracker may request.
    controller = os.environ.get("G1_CONTROLLER", "") or "custom"
    if controller not in ("custom", "official", "sonic"):
        raise ValueError("G1_CONTROLLER must be custom, official or sonic")
    official = controller == "official"
    tracking_override = {
        "official": "forward_tracking_official.yaml",
        "sonic": "forward_tracking_sonic.yaml",
    }.get(controller)
    bridge_share = get_package_share_directory("navigation_bridge")
    parameters = [
        os.path.join(share, "config", "gcopter_param.yaml"),
        os.path.join(mpc_share, "config", "g1_mpc.yaml"),
        os.path.join(mpc_share, "config", "mpc_param.yaml"),
        os.path.join(bridge_share, "config",
                     "navigation_bridge_official.yaml" if official else "navigation_bridge.yaml"),
        os.path.join(mpc_share, "config", "forward_tracking.yaml"),
    ] + ([os.path.join(mpc_share, "config", tracking_override)] if tracking_override else []) + [
        {"queue.enabled": queue_enabled},
    ]
    return [relative] + ([
        Node(package="navigation_bridge", executable="waypoint_queue", name="waypoint_queue",
             # The store path comes from the owning shell entry; the supervisor's automatic
             # relaunch inherits it, so only a fault restart restores the persisted queue.
             parameters=[{"codex_adapter": codex,
                          "queue.store_path": os.environ.get("G1_QUEUE_STORE", "")}], output="both"),
    ] if queue_enabled else []) + [
        planner,
        Node(package="mpc_tracking", executable="forward_path_tracking", name="g1_forward_path_tracking",
             parameters=parameters, output="both", condition=IfCondition(LaunchConfiguration("mpc"))),
    ]


def generate_launch_description():
    share = get_package_share_directory("g1_navigation_bringup")
    with open(os.path.join(share, "config", "cloud_bridge_param.yaml"), encoding="utf-8") as stream:
        bridge = yaml.safe_load(stream)["/**"]["ros__parameters"]
    # Foxy 组合节点显式传入字典，避免参数文件的通配节点名在加载组件时丢失。
    with open(os.path.join(share, "config", "rog_map_param.yaml"), encoding="utf-8") as stream:
        rog_parameters = yaml.safe_load(stream)["/**"]["ros__parameters"]
    bridge["cloud_bridge"]["image_path"] = os.path.join(share, "maps", bridge["cloud_bridge"]["image_filename"])
    bridge["cloud_bridge"]["prior_free_map_path"] = ""
    # 去地面过滤器：把 /cloud_registered 逐帧去地面后交给 ROG-Map，参数见 ground_filter_param.yaml。
    with open(os.path.join(share, "config", "ground_filter_param.yaml"), encoding="utf-8") as stream:
        ground_parameters = yaml.safe_load(stream)["/**"]["ros__parameters"]
    container = ComposableNodeContainer(
        name="g1_map_components", namespace="", package="rclcpp_components",
        executable="component_container_mt", output="both",
        composable_node_descriptions=[
            ComposableNode(package="map_bridge", plugin="Component_Ground_Filter", name="g1_ground_filter",
                           parameters=[ground_parameters]),
            ComposableNode(package="rog_map", plugin="rog_map::Component_ROGMap", name="g1_rog_map",
                           parameters=[rog_parameters, {"fusion_grid_enabled": ParameterValue(
                               LaunchConfiguration("codex_adapter"), value_type=bool)}]),
            ComposableNode(package="map_bridge", plugin="Component_Map_Bridge", name="g1_map_bridge",
                           parameters=[bridge]),
        ])
    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=_critical_process_exited)),
        DeclareLaunchArgument("mpc", default_value="true", description="Start selected trajectory controller"),
        DeclareLaunchArgument("codex_adapter", default_value="false", description="Expose Codex receipts on the native waypoint queue"),
        DeclareLaunchArgument("navigation_backend", default_value="classic",
                              description="MINCO chain controller: classic or legacy"),
        container,
        OpaqueFunction(function=_navigation_nodes),
    ])
