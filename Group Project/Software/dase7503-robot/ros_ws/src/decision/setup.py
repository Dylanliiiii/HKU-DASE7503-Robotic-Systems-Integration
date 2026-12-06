from setuptools import find_packages, setup
setup(
    name='decision', version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/decision']),
                ('share/decision', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Ray Li', maintainer_email='utility33@qq.com',
    description='QR observation monitor and Nav2 mission coordinator', license='Proprietary', tests_require=['pytest'],
    entry_points={'console_scripts': ['observation_monitor = decision.observation_monitor:main',
                                       'cargo_support = decision.cargo_support:main',
                                       'run_mission = decision.mission:main']},
)
