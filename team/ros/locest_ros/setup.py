from glob import glob
from setuptools import setup
setup(name='locest_ros', version='0.1.0', packages=['locest_ros'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/locest_ros']),
                  ('share/locest_ros', ['package.xml']), ('share/locest_ros/launch', glob('launch/*.py'))],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': ['locest_node = locest_ros.node:main', 'obstacle_node = locest_ros.obstacle_node:main']})
