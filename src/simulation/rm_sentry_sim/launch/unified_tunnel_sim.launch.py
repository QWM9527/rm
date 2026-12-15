"""Simulation-only safety supervisor and gimbal adapter for unified tunnel tests.

Synthetic health/localization/interlock/clearance inputs are produced by the
verification harness. This launch only wires the repository safety node to the
simulation gimbal adapter message chain.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('assume_passable_at_80',default_value='false',choices=['true','false']),
        Node(package='rm_sentry_control',executable='safety_supervisor',name='safety_supervisor',output='screen',
             remappings=[('chassis/feedback','/sim/nav_odom')],
             parameters=[{'use_sim_time':True,'stage_timeout':600.0,'moving_fold':True}]),
        Node(package='rm_sentry_sim',executable='tunnel_gimbal_adapter.py',name='sim_tunnel_gimbal_adapter',output='screen',
             remappings=[('/sim/tunnel_mechanics','/sentry/tunnel_state')],
             parameters=[{'use_sim_time':True,
                          'assume_passable_at_80':ParameterValue(LaunchConfiguration('assume_passable_at_80'),value_type=bool),
                          'fold_deg':80.0,'tolerance_deg':1.0}]),
    ])
