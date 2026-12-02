#!/usr/bin/env python3
"""Check launch installation files only; never creates ROS nodes or devices."""
import argparse
import os
from pathlib import Path
import sys


def requirements(actuate, controller='custom', radar_only=False):
    """Packages and files used by the default Codex navigation launch."""
    if actuate and controller == 'sonic':
        return {'launch': ((), ()), 'launch_ros': ((), ()),
                'navigation_bridge': (('navigation_bridge_node',), ('navigation_bridge.launch.py',))}
    packages = {
        'launch': ((), ()),
        'launch_ros': ((), ()),
        'g1_navigation_bringup': (('navigation_diagnostics.py',),
                                  ('fusion.launch.py', 'localization.launch.py', 'navigation.launch.py')),
        'point_lio_enhance': (('point_lio_enhance_node',), ()),
        'rclcpp_components': (('component_container_mt',), ()),
        'rog_map': ((), ()),
        'map_bridge': ((), ()),
        'gcopter': (('global_planning',), ()),
        'mpc_tracking': (('forward_path_tracking',), ()),
        'navigation_bridge': (('waypoint_queue', 'relative_goal_bridge'), ()),
        'lidar_fusion': (('navigation_manager',), ()),
    }
    if actuate or (controller == 'sonic' and not radar_only):
        executables, _ = packages['navigation_bridge']
        packages['navigation_bridge'] = (
            executables + ('navigation_bridge_node',) +
            (('navigation_bridge_sdk_node',) if controller != 'sonic' else ()) +
            (('g1_arm_sdk_node',) if controller == 'official' else ()),
            ('navigation_bridge.launch.py',))
    return packages


def configuration(actuate, controller='custom'):
    """Parameter files the selected controller needs, per package."""
    if controller == 'sonic' and actuate:
        return {'navigation_bridge': ('navigation_bridge.yaml', 'g1_arm_model.json')}
    if controller == 'sonic':
        return {'mpc_tracking': ('forward_tracking_sonic.yaml',)}
    if actuate and controller == 'official':
        return {'navigation_bridge': ('navigation_bridge_official.yaml', 'g1_arm_model.json'),
                'mpc_tracking': ('forward_tracking_official.yaml',)}
    return {}


def check_install(actuate, get_prefix, expected_install=None, controller='custom', radar_only=False):
    problems = []
    for package, (executables, launches) in requirements(actuate, controller, radar_only).items():
        try:
            prefix = Path(get_prefix(package))
        except LookupError:
            problems.append('缺少 ROS 包：' + package)
            continue
        if expected_install is not None and package not in {'launch', 'launch_ros', 'rclcpp_components'}:
            expected_prefix = Path(expected_install) / package
            if prefix.resolve() != expected_prefix.resolve():
                problems.append('ROS 包 ' + package + ' 解析到其他安装：' + str(prefix) +
                                '；应使用本工作区：' + str(expected_prefix))
                continue
        for executable in executables:
            path = prefix / 'lib' / package / executable
            if not path.is_file():
                problems.append('缺少可执行文件：' + str(path))
            elif not os.access(path, os.X_OK):
                problems.append('文件不可执行：' + str(path))
        for launch in launches:
            path = prefix / 'share' / package / 'launch' / launch
            if not path.is_file():
                problems.append('缺少 launch 文件：' + str(path))
        for name in configuration(actuate, controller).get(package, ()):
            path = prefix / 'share' / package / 'config' / name
            if not path.is_file():
                problems.append('缺少配置文件：' + str(path))
    return problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--actuate', choices=('true', 'false'), required=True)
    parser.add_argument('--controller', choices=('custom', 'official', 'sonic'), default='custom')
    parser.add_argument('--radar-only', action='store_true')
    args = parser.parse_args(argv)
    if args.radar_only and (args.actuate != 'false' or args.controller != 'sonic'):
        parser.error('--radar-only requires --actuate false --controller sonic')
    root = Path(__file__).resolve().parents[1]
    try:
        from ament_index_python.packages import get_package_prefix
    except ImportError:
        problems = ['缺少 ament_index_python；当前环境未加载完整 ROS 安装']
    else:
        problems = check_install(args.actuate == 'true', get_package_prefix, root / 'install',
                                 args.controller, args.radar_only)
    if problems:
        print('启动所需的 ROS 安装检查失败：', file=sys.stderr)
        for problem in problems:
            print('  - ' + problem, file=sys.stderr)
        print('请先成功构建本工作区：bash ' + str(root / 'scripts/fusion_control.sh') + ' build',
              file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
