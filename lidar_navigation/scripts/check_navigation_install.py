#!/usr/bin/env python3
"""Check launch installation files only; never creates ROS nodes or devices."""
import argparse
import os
from pathlib import Path
import sys


def requirements(actuate):
    """Executables and launches used by the selected LightNav bringup mode."""
    packages = {
        'launch': ((), ()),
        'launch_ros': ((), ()),
        'g1_navigation_bringup': (('navigation_diagnostics.py',),
                                  ('fusion.launch.py', 'localization.launch.py')),
        'point_lio_enhance': (('point_lio_enhance_node',), ()),
    }
    if actuate:
        packages['mpc_tracking'] = (('forward_path_tracking',), ())
        packages['navigation_bridge'] = (('navigation_bridge_node', 'navigation_bridge_sdk_node'),
                                         ('navigation_bridge.launch.py',))
    return packages


def configuration(actuate):
    files = {'point_lio_enhance': ('g1_lio.yaml', 'lifecycle_restart.yaml')}
    if actuate:
        files.update({'navigation_bridge': ('navigation_bridge.yaml',),
                      'mpc_tracking': ('forward_tracking.yaml',)})
    return files


def check_install(actuate, get_prefix, expected_install=None):
    problems = []
    for package, (executables, launches) in requirements(actuate).items():
        try:
            prefix = Path(get_prefix(package))
        except LookupError:
            problems.append('缺少 ROS 包：' + package)
            continue
        if expected_install is not None and package not in {'launch', 'launch_ros'}:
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
        for name in configuration(actuate).get(package, ()):
            path = prefix / 'share' / package / 'config' / name
            if not path.is_file():
                problems.append('缺少配置文件：' + str(path))
    return problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--actuate', choices=('true', 'false'), required=True)
    args = parser.parse_args(argv)
    root = Path(__file__).resolve().parents[1]
    try:
        from ament_index_python.packages import get_package_prefix
    except ImportError:
        problems = ['缺少 ament_index_python；当前环境未加载完整 ROS 安装']
    else:
        problems = check_install(args.actuate == 'true', get_package_prefix, root / 'install')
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
