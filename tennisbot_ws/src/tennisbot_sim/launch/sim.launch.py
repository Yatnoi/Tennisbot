"""Start Gazebo with the courts, spawn TennisBot and connect it to ROS 2.

    ros2 launch tennisbot_sim sim.launch.py
    ros2 launch tennisbot_sim sim.launch.py x:=0.3 y:=-6.0 yaw:=0.0

Then run the robot's own nodes with use_sim_time, for example:
    ros2 run tennisbot_vision ball_detector_node --ros-args \
        --params-file src/tennisbot_vision/config/vision.yaml -p use_sim_time:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('tennisbot_sim')
    world = LaunchConfiguration('world')
    robot = ParameterValue(
        Command(['xacro ', os.path.join(share, 'urdf', 'tennisbot.urdf.xacro')]), value_type=str)
    sim_time = {'use_sim_time': True}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(
            share, 'worlds', 'three_courts.sdf')),
        # Default start: beside the centre court's right net post, facing into the court.
        DeclareLaunchArgument('x', default_value='0.4'),
        DeclareLaunchArgument('y', default_value='-6.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}, sim_time]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'tennisbot',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-z', '0.01', '-Y', LaunchConfiguration('yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')},
                         sim_time]),
        Node(package='tennisbot_sim', executable='sim_arm_node', parameters=[sim_time]),
    ])
