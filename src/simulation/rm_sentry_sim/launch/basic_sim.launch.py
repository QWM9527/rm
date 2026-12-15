"""Start a minimal Harmonic world and bridge its simulation topics to ROS 2."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    world = os.path.join(get_package_share_directory('rm_sentry_sim'), 'worlds', 'basic.sdf')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                             '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'])
    return LaunchDescription([gazebo, bridge])
