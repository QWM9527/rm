"""Run one experimental 16-second single-wheel test cycle."""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    package = get_package_share_directory('rm_sentry_sim')
    world = os.path.join(package, 'worlds', 'single_wheel_cycle.sdf')
    plugin_dir = os.path.join(get_package_prefix('rm_sentry_sim'), 'lib')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())
    return LaunchDescription([AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugin_dir), gazebo])
