"""Gazebo world, robot, controllers and sensor bridge. gui:=false runs server-only."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('mm_gazebo')
    urdf = os.path.join(get_package_share_directory('mm_description'),
                        'urdf', 'mobile_manipulator.urdf.xacro')
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '-v', '2', os.path.join(share, 'worlds', 'indoor.sdf')],
            output='screen', on_exit=Shutdown()),
        ExecuteProcess(cmd=['gz', 'sim', '-g'], condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[
            sim_time,
            {'robot_description': ParameterValue(Command(['xacro ', urdf]), value_type=str)}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', parameters=[
            sim_time, {'config_file': os.path.join(share, 'config', 'bridge.yaml')}]),
        Node(package='ros_gz_sim', executable='create', output='screen', arguments=[
            '-world', 'indoor', '-topic', 'robot_description',
            '-name', 'mobile_manipulator', '-z', '0.01']),
        Node(package='controller_manager', executable='spawner', output='screen', arguments=[
            'joint_state_broadcaster', 'diff_drive_controller', 'arm_controller',
            'gripper_controller', '--controller-manager-timeout', '120']),
    ])
