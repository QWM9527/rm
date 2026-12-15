"""Test MPPI controller with output disconnected from the vehicle."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    cfg=str(Path(get_package_share_directory('rm_sentry_sim'))/'config/controller_sim_experimental.yaml')
    return LaunchDescription([
        Node(package='nav2_controller',executable='controller_server',name='controller_server',output='screen',
             parameters=[cfg],remappings=[('cmd_vel','/sim/nav_cmd_vel_test')]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_sim_controller',
             parameters=[{'use_sim_time':True,'autostart':False,'node_names':['controller_server']}],output='screen'),
        # The controller's local costmap needs the localization TF, so do not
        # auto-activate it before that dependency exists.
        Node(package='rm_sentry_sim',executable='start_planner_when_localized.py',name='sim_controller_starter',
             output='screen',parameters=[{'manager_service':'/lifecycle_manager_sim_controller/manage_nodes'}])])
