"""Simulation-only lidar map using Gazebo ground truth, not estimated localization."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    rviz=Path(get_package_share_directory('rm_sentry_sim'))/'rviz/truth_3d_map.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('initial_pcd', default_value='', description='Optional prior truth map from the same unchanged Gazebo world'),
        DeclareLaunchArgument('voxel_size', default_value='0.1', description='Map voxel size in metres; e.g. 0.05 for denser maps'),
        DeclareLaunchArgument('max_voxels', default_value='300000', description='Maximum number of map voxels'),
        Node(package='rm_sentry_sim', executable='truth_cloud_map.py', output='screen',
             parameters=[{'initial_pcd': LaunchConfiguration('initial_pcd'), 'voxel_size': ParameterValue(LaunchConfiguration('voxel_size'), value_type=float), 'max_voxels': ParameterValue(LaunchConfiguration('max_voxels'), value_type=int)}]),
        Node(package='rm_sentry_sim', executable='map_ground_display_filter.py', output='screen',
             parameters=[{'input_topic':'/sim/truth_map','output_topic':'/sim/truth_map_no_floor'}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d',str(rviz)],
             parameters=[{'use_sim_time':True}], condition=IfCondition(LaunchConfiguration('rviz')), output='screen')])
