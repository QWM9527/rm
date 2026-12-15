"""Start the separately sourced, experimental Point-LIO process (no RViz)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def validate_profile(context):
    if LaunchConfiguration('wide_lidar').perform(context) == 'true':
        if LaunchConfiguration('dense').perform(context) != 'true' or LaunchConfiguration('mounted').perform(context) != 'true':
            raise ValueError('wide_lidar:=true requires dense:=true and mounted:=true')
    return []


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('rm_sentry_sim'), 'config')
    config = PythonExpression(["'", config_dir, "/point_lio_sim_' + ('dense' if '", LaunchConfiguration('dense'), "' == 'true' else 'experimental') + ('_mounted' if '", LaunchConfiguration('mounted'), "' == 'true' else '') + ('_wide' if '", LaunchConfiguration('wide_lidar'), "' == 'true' else '') + '.yaml'"])
    preview = PythonExpression(["'", config_dir, "/../rviz/point_lio_preview.rviz' if '", LaunchConfiguration('save_map'), "' == 'true' else '", config_dir, "/../rviz/point_lio_scans.rviz'"])
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('dense', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('mounted', default_value='false', choices=['true','false'], description='Use stage-35 CAD lidar mounting and simulated IMU offset'),
        DeclareLaunchArgument('wide_lidar', default_value='false', choices=['true','false'], description='Requires dense:=true mounted:=true and wide_lidar scene'),
        DeclareLaunchArgument('save_map', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('map_dir', default_value=os.path.expanduser('~/rm/sim_maps')),
        OpaqueFunction(function=validate_profile),
        Node(package='point_lio', executable='pointlio_mapping', parameters=[config], output='screen', respawn=True, respawn_delay=1.0),
        Node(package='rm_sentry_sim', executable='save_lio_cloud.py', output='screen',
             parameters=[{'directory': LaunchConfiguration('map_dir')}],
             condition=IfCondition(LaunchConfiguration('save_map'))),
        Node(package='rm_sentry_sim', executable='map_ground_display_filter.py', output='screen',
             condition=IfCondition(LaunchConfiguration('save_map'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', preview],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')),
             output='screen')])
