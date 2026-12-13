from setuptools import find_packages, setup

package_name = 'tennisbot_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/tennisbot_control/config', ['config/control.yaml']),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'capture_controller = tennisbot_control.capture_controller:main',
            'cmd_vel_node = tennisbot_control.cmd_vel_node:main',
            'odometry_node = tennisbot_control.odometry_node:main',
        ],
    },
)
