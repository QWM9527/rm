"""Candidate-only perception, deliberately not wired to mechanical permission."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('accumulation_seconds',default_value='3.0'),
        DeclareLaunchArgument('max_accumulated_points',default_value='300000'),
        DeclareLaunchArgument('floor_support_radius',default_value='1.0'),
        DeclareLaunchArgument('min_observed_cells',default_value='12'),
        DeclareLaunchArgument('min_observed_span_m',default_value='0.2'),
        DeclareLaunchArgument('min_rectangular_coverage',default_value='0.7'),
        Node(package='rm_sentry_sim',executable='tunnel_detector.py',parameters=[{
            'use_sim_time':True,
            'accumulation_seconds':ParameterValue(LaunchConfiguration('accumulation_seconds'),value_type=float),
            'max_accumulated_points':ParameterValue(LaunchConfiguration('max_accumulated_points'),value_type=int),
            'floor_support_radius':ParameterValue(LaunchConfiguration('floor_support_radius'),value_type=float),
            'min_observed_cells':ParameterValue(LaunchConfiguration('min_observed_cells'),value_type=int),
            'min_observed_span_m':ParameterValue(LaunchConfiguration('min_observed_span_m'),value_type=float),
            'min_rectangular_coverage':ParameterValue(LaunchConfiguration('min_rectangular_coverage'),value_type=float),
        }],output='screen')])
