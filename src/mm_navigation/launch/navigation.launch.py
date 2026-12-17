"""EKF + Nav2. slam:=true builds a map live; otherwise AMCL localizes on the saved map."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CMD_VEL_OUT = '/diff_drive_controller/cmd_vel'


def generate_launch_description():
    share = get_package_share_directory('mm_navigation')
    nav2 = os.path.join(share, 'config', 'nav2.yaml')
    slam = LaunchConfiguration('slam')
    sim_time = {'use_sim_time': True}

    def node(package, executable, name=None, extra=None, remap=None, condition=None):
        return Node(package=package, executable=executable, name=name or executable,
                    output='screen', parameters=[nav2, extra or {}],
                    remappings=remap or [], condition=condition)

    def lifecycle(name, nodes, condition=None):
        return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name,
                    output='screen', condition=condition,
                    parameters=[sim_time, {'autostart': True, 'node_names': nodes,
                                           'bond_timeout': 20.0}])

    localize = UnlessCondition(slam)
    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'indoor.yaml')),

        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[os.path.join(share, 'config', 'ekf.yaml')]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'use_sim_time': 'true',
                              'slam_params_file': os.path.join(share, 'config', 'slam.yaml')}.items(),
            condition=IfCondition(slam)),

        node('nav2_map_server', 'map_server', extra={'yaml_filename': LaunchConfiguration('map')},
             condition=localize),
        node('nav2_amcl', 'amcl', condition=localize),
        lifecycle('lifecycle_manager_localization', ['map_server', 'amcl'], localize),

        node('nav2_controller', 'controller_server', remap=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_planner', 'planner_server'),
        node('nav2_behaviors', 'behavior_server', remap=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_bt_navigator', 'bt_navigator'),
        node('nav2_velocity_smoother', 'velocity_smoother',
             remap=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', CMD_VEL_OUT)]),
        lifecycle('lifecycle_manager_navigation', [
            'controller_server', 'planner_server', 'behavior_server',
            'bt_navigator', 'velocity_smoother']),
    ])
