"""Connect planning and MPPI through a minimal Nav2 behavior tree."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    tree=str(Path(get_package_share_directory('rm_sentry_sim'))/'config/navigate_sim_experimental.xml')
    return LaunchDescription([
        Node(package='nav2_bt_navigator',executable='bt_navigator',name='bt_navigator',output='screen',parameters=[{
            'use_sim_time':True,'global_frame':'sim_lio_map','robot_base_frame':'sim_lio_imu',
            'odom_topic':'/sim/nav_odom','default_nav_to_pose_bt_xml':tree,
            'navigators':['navigate_to_pose'],'navigate_to_pose.plugin':'nav2_bt_navigator::NavigateToPoseNavigator',
            'default_server_timeout':1000,'wait_for_service_timeout':5000}]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_sim_navigator',output='screen',
             parameters=[{'use_sim_time':True,'autostart':True,'node_names':['bt_navigator']}])])
