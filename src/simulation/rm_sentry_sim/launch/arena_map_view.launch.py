"""Display an approximate arena slice and live simulated lidar in RViz."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rm_sentry_sim')
    map_server = Node(package='nav2_map_server', executable='map_server', name='sim_preview_map_server',
                      output='screen', parameters=[{'yaml_filename': os.path.join(share, 'maps', 'arena_preview.yaml'),
                          'topic_name': '/sim/preview_map', 'frame_id': 'sim_odom', 'use_sim_time': True}])
    lifecycle = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='sim_preview_lifecycle',
                     output='screen', parameters=[{'use_sim_time': True, 'autostart': True,
                         'node_names': ['sim_preview_map_server']}])
    marker = Node(package='rm_sentry_sim', executable='map_preview_marker.py', output='screen')
    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', os.path.join(share, 'rviz', 'arena_preview.rviz')],
                parameters=[{'use_sim_time': True}])
    return LaunchDescription([map_server, lifecycle, marker, rviz])
