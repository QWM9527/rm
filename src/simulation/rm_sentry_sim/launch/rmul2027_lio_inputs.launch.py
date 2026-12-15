"""Experimental generic 3-D lidar, IMU and ground-truth odometry in the RMUL arena."""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    world_dir = os.path.join(get_package_share_directory('rm_sentry_sim'), 'worlds')
    world = PythonExpression(["'", world_dir, "/rmul2027_lio_fast.sdf' if '", LaunchConfiguration('fast'), "' == 'true' else '", world_dir, "/rmul2027_lio.sdf'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  arguments=['/sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                             '/sim/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                             '/sim/lidar3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                             '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                             '/sim/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                             '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                             '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    laser_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                    arguments=['--x','0','--y','0','--z','0.2', '--roll','0','--pitch','0','--yaw','0',
                               '--frame-id','sim_base_link','--child-frame-id','sim_laser_link'], output='screen')
    adapter = Node(package='rm_sentry_sim', executable='lio_cloud_adapter.py', output='screen')
    lidar3d_tf = Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--x','0','--y','0','--z','0.2','--frame-id','sim_base_link','--child-frame-id','sim_lidar3d_link'], output='screen')
    imu_tf = Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--x','0','--y','0','--z','0.2','--frame-id','sim_base_link','--child-frame-id','sim_imu_link'], output='screen')
    viewer = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('rm_sentry_sim'), 'launch', 'arena_map_view.launch.py')), condition=IfCondition(LaunchConfiguration('rviz')))
    return LaunchDescription([DeclareLaunchArgument('fast',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('rviz',default_value='false',choices=['true','false']),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',os.path.join(get_package_prefix('rm_sentry_sim'),'lib')),
        gazebo, bridge, laser_tf, lidar3d_tf, imu_tf, adapter, viewer])
