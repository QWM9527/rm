"""Drive a chassis with an explicitly provisional static gimbal visual."""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rm_sentry_sim')
    world_dir = os.path.join(share, 'worlds')
    world = PythonExpression(["'", world_dir, "/rmul2027_gimbal_preview_fast.sdf' if '", LaunchConfiguration('fast'), "' == 'true' else '", world_dir, "/rmul2027_gimbal_preview.sdf'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world], 'on_exit_shutdown': 'true'}.items())
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  arguments=['/sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                             '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    return LaunchDescription([DeclareLaunchArgument('fast', default_value='false', choices=['true','false']),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.path.join(get_package_prefix('rm_sentry_sim'), 'lib')),
        gazebo, bridge])
