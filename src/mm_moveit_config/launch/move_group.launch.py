import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('mm_description'),
                        'urdf', 'mobile_manipulator.urdf.xacro')
    config = (
        MoveItConfigsBuilder('mobile_manipulator', package_name='mm_moveit_config')
        .robot_description(file_path=urdf)
        .robot_description_semantic(file_path='config/mobile_manipulator.srdf')
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'],
                            default_planning_pipeline='ompl')
        .to_moveit_configs())
    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[config.to_dict(), {
                 'use_sim_time': True,
                 'publish_robot_description_semantic': True,
                 # Software rendering can run slower than real time
                 'trajectory_execution.allowed_execution_duration_scaling': 4.0,
                 'trajectory_execution.allowed_goal_duration_margin': 5.0,
                 'trajectory_execution.allowed_start_tolerance': 0.05,
             }]),
    ])
