"""Whole system. Arguments: gui, rviz, slam, mission (true runs the mission on start)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, file, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', file)),
        launch_arguments=arguments.items())


def generate_launch_description():
    arg = LaunchConfiguration
    sim_time = [{'use_sim_time': True}]
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('mission', default_value='false'),
        include('mm_gazebo', 'sim.launch.py', gui=arg('gui')),
        include('mm_navigation', 'navigation.launch.py', slam=arg('slam')),
        include('mm_moveit_config', 'move_group.launch.py'),
        Node(package='mm_mission', executable='detector', output='screen', parameters=sim_time),
        Node(package='mm_mission', executable='mission', output='screen',
             condition=IfCondition(arg('mission'))),
        Node(package='rviz2', executable='rviz2', parameters=sim_time,
             arguments=['-d', os.path.join(get_package_share_directory('mm_mission'),
                                           'config', 'mission.rviz')],
             condition=IfCondition(arg('rviz'))),
    ])
