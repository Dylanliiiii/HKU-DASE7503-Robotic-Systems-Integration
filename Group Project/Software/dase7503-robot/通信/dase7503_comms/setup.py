from setuptools import find_packages, setup

package_name = 'dase7503_comms'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/chassis_bridge.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='DASE7503 Group',
    maintainer_email='group@example.com',
    description='Nav2 <-> ESP32 chassis serial bridge (v4 protocol)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'chassis_bridge = dase7503_comms.chassis_bridge:main',
        ],
    },
)
