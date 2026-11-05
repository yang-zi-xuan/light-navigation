from pathlib import Path
from setuptools import find_packages, setup

package_name = "g1_console"
data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml", "README.md", "DESIGN.md", "PARAMETERS.md", "requirements-foxy.txt", "SOURCE_SNAPSHOT.json", "MIGRATION_SOURCE_20261105.json", "LOCAL_DEPLOYMENT.md"]),
    ("share/" + package_name + "/config", [str(p) for p in Path("config").glob("*.yaml")]),
    ("share/" + package_name + "/launch", [str(p) for p in Path("launch").glob("*.launch.py")]),
]
# 递归收集已构建前端的各子目录，安装到 ament share 下对应路径。
for directory in sorted(Path("web/dist").rglob("*")):
    if directory.is_dir():
        files = [str(p) for p in directory.iterdir() if p.is_file()]
        if files:
            data_files.append(("share/" + package_name + "/" + str(directory), files))
# dist 根目录文件另行收集，确保 index.html 等入口随包安装。
if Path("web/dist").exists():
    data_files.append(
        (
            "share/" + package_name + "/web/dist",
            [str(p) for p in Path("web/dist").iterdir() if p.is_file()],
        )
    )
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(include=["g1_console", "g1_console.*"]),
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="G1 Developers",
    maintainer_email="maintainer@example.com",
    description="ROS 2 G1 lidar, localization and map console",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "console_server = g1_console.server:main",
        ]
    },
)
