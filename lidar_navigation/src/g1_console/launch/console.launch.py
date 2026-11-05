# 只启动 Web 网关，雷达、LIO、导航和机身控制使用各自入口。
"""Launch the console with the current ROS and Python environment."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.events import Shutdown
from launch.substitutions import EnvironmentVariable, FindExecutable, LaunchConfiguration


# 子进程失败必须反馈给 ros2 launch；用户正常关闭 launch 时不重复报告错误。
def _gateway_exited(event, context):
    if not context.is_shutdown and event.returncode != 0:
        raise RuntimeError(f"Console gateway exited with code {event.returncode}")
    return [EmitEvent(event=Shutdown(reason="Console gateway stopped"))]


# 校验网络与 ROS 参数，再由 launch 管理唯一网关子进程及其退出。
def _start_gateway(context):
    domain = LaunchConfiguration("domain_id").perform(context)
    port = LaunchConfiguration("port").perform(context)
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        raise ValueError("domain_id must be an integer from 0 to 232")
    if not port.isdecimal() or not 1024 <= int(port) <= 65535:
        raise ValueError("port must be an integer from 1024 to 65535")
    enable_goals = LaunchConfiguration("enable_goals").perform(context).lower()
    if enable_goals not in ("true", "false"):
        raise ValueError("enable_goals must be true or false")
    return [
        ExecuteProcess(
            cmd=[
                LaunchConfiguration("python_executable"),
                "-m",
                "g1_console.server",
                "--profile",
                LaunchConfiguration("profile"),
                "--port",
                str(int(port)),
                "--web-root",
                LaunchConfiguration("web_root"),
            ] + (["--enable-goals"] if enable_goals == "true" else ["--disable-goals"]),
            additional_env={"ROS_DOMAIN_ID": str(int(domain))},
            output="screen",
            on_exit=_gateway_exited,
        )
    ]


# 从 ament 资源取得默认路径；安装的 index.html 可链接到源码构建产物。
def generate_launch_description():
    share = Path(get_package_share_directory("g1_console"))
    web_root = (share / "web" / "dist" / "index.html").resolve().parent
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile",
                default_value=str(share / "config" / "observe.yaml"),
                description="Read-only console YAML profile",
            ),
            DeclareLaunchArgument(
                "domain_id",
                default_value=EnvironmentVariable("ROS_DOMAIN_ID", default_value="0"),
                description="ROS domain matching the data producers, 0 to 232",
            ),
            DeclareLaunchArgument(
                "port", default_value="8875", description="Loopback HTTP port, 1024 to 65535"
            ),
            DeclareLaunchArgument(
                "python_executable",
                default_value=EnvironmentVariable(
                    "G1_CONSOLE_PYTHON", default_value=FindExecutable(name="python3")
                ),
                description="Python with rclpy, aiohttp and PyYAML; defaults to current PATH",
            ),
            DeclareLaunchArgument(
                "web_root",
                default_value=str(web_root),
                description="Built frontend directory containing index.html and assets",
            ),
            DeclareLaunchArgument(
                "enable_goals", default_value="false",
                description="Enable planning goal topic only; no actuator control",
            ),
            OpaqueFunction(function=_start_gateway),
        ]
    )
