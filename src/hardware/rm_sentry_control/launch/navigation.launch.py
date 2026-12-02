"""Hardware navigation assembly, no motor output until explicitly connected and armed."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def assemble(context):
    get=lambda key:LaunchConfiguration(key).perform(context)
    for key in ['map','prior_pcd_file','params_file']:
        if not os.path.isfile(get(key)): raise RuntimeError(key+' must point to an existing calibrated file')
    if get('calibration_confirmed').lower()!='true':
        raise RuntimeError('Set calibration_confirmed:=true after checking MID360 IP, extrinsics, gravity and robot TF')
    upstream=get_package_share_directory('pb2025_nav_bringup')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(upstream,'launch','rm_navigation_reality_launch.py')),launch_arguments={
        'namespace':'','map':get('map'),'prior_pcd_file':get('prior_pcd_file'),
        'params_file':get('params_file'),'use_sim_time':'False','use_rviz':get('use_rviz'),
        'use_robot_state_pub':'False','use_composition':'False','slam':'False'}.items()),
        Node(package='rm_sentry_control',executable='guard',parameters=[{'require_localization':True}],output='screen')]

def generate_launch_description():
    own=get_package_share_directory('rm_sentry_control')
    return LaunchDescription([
        DeclareLaunchArgument('map'),DeclareLaunchArgument('prior_pcd_file'),
        DeclareLaunchArgument('params_file',default_value=os.path.join(own,'config','navigation.yaml')),
        DeclareLaunchArgument('calibration_confirmed',default_value='false'),
        DeclareLaunchArgument('use_rviz',default_value='false'),OpaqueFunction(function=assemble)])
