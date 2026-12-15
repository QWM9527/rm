"""Experimental single-wheel suspension and contact bench."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    world_dir = os.path.join(get_package_share_directory('rm_sentry_sim'), 'worlds')
    world = PythonExpression(["'", world_dir, "/single_wheel_lifted.sdf' if '", LaunchConfiguration('lifted'), "' == 'true' else '", world_dir, "/single_wheel_bench.sdf'"])
    return LaunchDescription([DeclareLaunchArgument('lifted', default_value='false', choices=['true', 'false'], description='Fix the test fixture 4 cm above its initial pose'), IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())])
