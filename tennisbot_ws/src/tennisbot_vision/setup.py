from setuptools import find_packages, setup

package_name = 'tennisbot_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/tennisbot_vision/config', ['config/vision.yaml', 'config/camera.yaml']),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yatnoi',
    maintainer_email='145746735+Yatnoi@users.noreply.github.com',
    description='TennisBot vision: tennis ball detection, tracking and ranging.',
    license='All rights reserved',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ball_detector_node = tennisbot_vision.ball_detector_node:main',
            'gesture_probe = tennisbot_vision.gesture_probe:main',
        ],
    },
)
