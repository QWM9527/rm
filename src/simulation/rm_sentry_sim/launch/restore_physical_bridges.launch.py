"""Reconnect ROS interfaces to an already-running stage-35 physical scene.

Use only when the scene's original bridge processes have exited. Starting a
second bridge in the same ROS domain can duplicate messages and TF publishers.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            '/sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/sim/gimbal_pose_deg@geometry_msgs/msg/Vector3]gz.msgs.Vector3d',
            '/sim/gimbal_state_deg@geometry_msgs/msg/Vector3[gz.msgs.Vector3d',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            '/sim/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/sim/lidar3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/sim/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']),
        *[Node(package='tf2_ros', executable='static_transform_publisher', output='screen',
               arguments=['--x',x,'--y',y,'--z',z,'--frame-id','sim_base_link','--child-frame-id',child])
          for child,x,y,z in (('sim_laser_link','0','0','0.2'),
                              ('sim_lidar3d_link','0.05575972','-0.16627114','0.15428337'),
                              ('sim_imu_link','0','0','0.2'))],
        Node(package='rm_sentry_sim', executable='lio_cloud_adapter.py', output='screen')])
