from setuptools import find_packages, setup

package_name = 'tennisbot_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/base.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yatnoi',
    maintainer_email='145746735+Yatnoi@users.noreply.github.com',
    description='TennisBot base: wheel motors, odometry and the ball chamber arm.',
    license='All rights reserved',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'base_node = tennisbot_base.base_node:main',
            'arm_node = tennisbot_base.arm_node:main',
            'motor_cli = tennisbot_base.cli:main',
            'move = tennisbot_base.move:main',
            'record = tennisbot_base.record:main',
            'speed_sweep = tennisbot_base.speed_sweep:main',
        ],
    },
)
