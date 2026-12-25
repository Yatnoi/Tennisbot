from setuptools import find_packages, setup

package_name = 'tennisbot_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/retrieve.yaml',
                                               'config/retrieve_sim.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yatnoi',
    maintainer_email='145746735+Yatnoi@users.noreply.github.com',
    description='TennisBot mission: ball retrieval and delivery, and later the main loop.',
    license='All rights reserved',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'retrieve_node = tennisbot_mission.retrieve_node:main',
            'fetch = tennisbot_mission.fetch:main',
        ],
    },
)
