from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    config=PathJoinSubstitution([FindPackageShare('rm_sentry_control'),'config','control.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('mock',default_value='true'),
        DeclareLaunchArgument('patrol',default_value='false'),
        Node(package='rm_sentry_control',executable='guard',parameters=[config],output='screen'),
        Node(package='rm_sentry_control',executable='mock',condition=IfCondition(LaunchConfiguration('mock')),output='screen'),
        Node(package='rm_sentry_control',executable='patrol',parameters=[config],condition=IfCondition(LaunchConfiguration('patrol')),output='screen')])
