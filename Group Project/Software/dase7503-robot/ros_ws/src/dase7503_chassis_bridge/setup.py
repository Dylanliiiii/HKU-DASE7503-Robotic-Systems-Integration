from glob import glob
from setuptools import find_packages, setup

name='dase7503_chassis_bridge'
setup(name=name,version='0.1.0',packages=find_packages(exclude=['test']),
      data_files=[('share/ament_index/resource_index/packages',['resource/'+name]),
                  ('share/'+name,['package.xml','README.md']),
                  ('share/'+name+'/config',glob('config/*.yaml')),
                  ('share/'+name+'/launch',glob('launch/*.launch.py'))],
      install_requires=['setuptools'],tests_require=['pytest'],zip_safe=True,
      maintainer='DASE7503 Group',maintainer_email='group@example.com',
      description='ROS serial chassis adapter for v2/v4 and v5 lift execution',license='Apache-2.0',
      entry_points={'console_scripts':['serial_bridge = dase7503_chassis_bridge.ros_node:main',
                                      'wheel_odometry = dase7503_chassis_bridge.wheel_odometry:main']})
