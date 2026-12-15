"""Simulation-only gimbal adapter; clearance/interlock inputs default false."""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('assume_passable_at_80',default_value='false',choices=['true','false']),Node(package='rm_sentry_sim',executable='tunnel_gimbal_adapter.py',
        name='sim_tunnel_gimbal_adapter',parameters=[{'assume_passable_at_80':ParameterValue(LaunchConfiguration('assume_passable_at_80'),value_type=bool),'use_sim_time':True,'fold_deg':80.0,'tolerance_deg':1.0}],output='screen')])
