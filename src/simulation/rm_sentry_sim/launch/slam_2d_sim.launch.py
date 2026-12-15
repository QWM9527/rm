"""Experimental 2D SLAM using generic planar lidar and Gazebo ground truth TF."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    share = Path(get_package_share_directory('rm_sentry_sim'))
    slam = Path(get_package_share_directory('slam_toolbox'))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam/'launch/online_async_launch.py')),
            launch_arguments={'slam_params_file': str(share/'config/slam_2d_ground_truth.yaml'), 'use_sim_time': 'true', 'use_lifecycle_manager': 'true'}.items()),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='sim_slam_lifecycle_manager', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['slam_toolbox']}]),
        Node(package='rm_sentry_sim', executable='map_marker_view.py', output='screen'),
        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(share/'rviz/slam_2d_sim.rviz')],
             parameters=[{'use_sim_time': True}])])
