"""Run the experimental four-wheel robot in the RMUL 2027 arena."""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    world_dir = os.path.join(get_package_share_directory('rm_sentry_sim'), 'worlds')
    world = PythonExpression(["'", world_dir, "/rmul2027_drive_fast.sdf' if '", LaunchConfiguration('fast'), "' == 'true' else '", world_dir, "/rmul2027_drive.sdf'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  arguments=['/sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                             '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    return LaunchDescription([DeclareLaunchArgument('fast', default_value='false', choices=['true', 'false'], description='Use approximate roller contact hulls'), AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',
                               os.path.join(get_package_prefix('rm_sentry_sim'), 'lib')), gazebo, bridge])
