from setuptools import setup

setup(name='lidar_fusion', version='0.1.0', packages=['lidar_fusion'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/lidar_fusion']),
                  ('share/lidar_fusion', ['package.xml'])],
      entry_points={'console_scripts': ['navigation_manager = lidar_fusion.queue_observer:main']})
