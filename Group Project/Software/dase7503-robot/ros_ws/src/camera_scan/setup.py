from setuptools import find_packages, setup
setup(
    name='camera_scan', version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/camera_scan']),
                ('share/camera_scan', ['package.xml'])],
    package_data={'camera_scan': ['models/*']},
    install_requires=['setuptools'], zip_safe=False,
    maintainer='Ray Li', maintainer_email='utility33@qq.com',
    description='Offline WeChat QR decoding and ROS observations', license='Proprietary', tests_require=['pytest'],
    entry_points={'console_scripts': ['mock_scanner = camera_scan.mock_scanner:main',
                                      'image_scanner = camera_scan.image_scanner:main',
                                      'qr_logger = camera_scan.qr_logger:main']},
)
