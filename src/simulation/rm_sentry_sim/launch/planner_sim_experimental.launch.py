"""Planning-only simulation preview; no controller or velocity output."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    config=str(Path(get_package_share_directory('rm_sentry_sim'))/'config/planner_sim_experimental.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Review-only occupancy map; not validated for autonomous travel'),
        Node(package='nav2_map_server',executable='map_server',name='map_server',output='screen',
             parameters=[config,{'yaml_filename':LaunchConfiguration('map')}]),
        Node(package='nav2_planner',executable='planner_server',name='planner_server',output='screen',parameters=[config]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_sim_planner',output='screen',
             parameters=[{'use_sim_time':True,'autostart':False,'node_names':['map_server','planner_server']}]),
        Node(package='rm_sentry_sim',executable='start_planner_when_localized.py',output='screen')])
