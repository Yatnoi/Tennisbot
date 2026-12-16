from glob import glob

from setuptools import setup

package_name = 'tennisbot_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/meshes', glob('meshes/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yatnoi',
    description='Gazebo simulation of TennisBot.',
    maintainer_email='145746735+Yatnoi@users.noreply.github.com',
    license='All rights reserved',
    entry_points={
        'console_scripts': [
            'sim_arm_node = tennisbot_sim.sim_arm_node:main',
        ],
    },
)
