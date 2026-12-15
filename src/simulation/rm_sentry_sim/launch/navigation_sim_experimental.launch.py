"""Isolated simulation navigation chain; gate is opt-in and time/distance limited."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,GroupAction,IncludeLaunchDescription,TimerAction
from launch.conditions import IfCondition,UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    share=Path(get_package_share_directory('rm_sentry_sim'))
    launch=share/'launch'; config=share/'config'
    def include(name,**args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch/name)),launch_arguments=args.items())
    return LaunchDescription([
        DeclareLaunchArgument('truth_localization',default_value='false',choices=['true','false']),
        Node(package='rm_sentry_sim',executable='algorithm_localization.py',condition=IfCondition(LaunchConfiguration('truth_localization')),parameters=[{'use_sim_time':True}]),
        DeclareLaunchArgument('pcd',description='Simulation truth-assisted PCD from the same arena and coordinate frame'),
        DeclareLaunchArgument('map',description='Experimental projected occupancy map; not validated for general navigation'),
        DeclareLaunchArgument('enable_gate',default_value='false',choices=['true','false'],description='Allow a bounded simulation-only motion test'),
        DeclareLaunchArgument('tunnel_accumulation_seconds',default_value='3.0',description='Candidate cloud accumulation window; longer windows help slow approaches'),
        DeclareLaunchArgument('tunnel_max_accumulated_points',default_value='300000'),
        DeclareLaunchArgument('tunnel_floor_support_radius',default_value='1.0'),
        DeclareLaunchArgument('tunnel_min_observed_cells',default_value='12'),
        DeclareLaunchArgument('tunnel_min_observed_span_m',default_value='0.2'),
        DeclareLaunchArgument('tunnel_min_rectangular_coverage',default_value='0.7'),
        DeclareLaunchArgument('rviz',default_value='true',choices=['true','false'],description='Show terrain and planned path'),
        GroupAction(condition=UnlessCondition(LaunchConfiguration('truth_localization')),scoped=True,actions=[include('point_lio_sim.launch.py',mounted='true',dense='true',wide_lidar='true',rviz='false')]),
        include('tunnel_perception_sim.launch.py',
                accumulation_seconds=LaunchConfiguration('tunnel_accumulation_seconds'),
                max_accumulated_points=LaunchConfiguration('tunnel_max_accumulated_points'),
                floor_support_radius=LaunchConfiguration('tunnel_floor_support_radius'),
                min_observed_cells=LaunchConfiguration('tunnel_min_observed_cells'),
                min_observed_span_m=LaunchConfiguration('tunnel_min_observed_span_m'),
                min_rectangular_coverage=LaunchConfiguration('tunnel_min_rectangular_coverage')),
        Node(package='rm_sentry_sim',executable='lio_odom_tf.py',condition=UnlessCondition(LaunchConfiguration('truth_localization')),parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='rm_sentry_sim',executable='sim_velocity_odom.py',output='screen'),
        Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x','0','--y','0','--z','0','--frame-id','sim_lio_odom','--child-frame-id','odom']),
        Node(package='loam_interface',executable='loam_interface_node',name='loam_interface',output='screen',parameters=[{
            'use_sim_time':True,'state_estimation_topic':'/aft_mapped_to_init','registered_scan_topic':'/cloud_registered',
            'odom_frame':'sim_lio_odom','base_frame':'sim_lio_imu','lidar_frame':'sim_lio_imu'}]),
        Node(package='terrain_analysis',executable='terrainAnalysis',name='terrain_analysis',output='screen',
             parameters=[str(config/'terrain_sim_experimental.yaml'),{'use_sim_time':True}]),
        Node(package='terrain_analysis_ext',executable='terrainAnalysisExt',name='terrain_analysis_ext',output='screen',
             parameters=[str(config/'terrain_sim_experimental.yaml'),{'use_sim_time':True}]),
        Node(package='small_gicp_relocalization',executable='small_gicp_relocalization_node',condition=UnlessCondition(LaunchConfiguration('truth_localization')),name='small_gicp_relocalization',output='screen',
             parameters=[str(config/'gicp_sim_experimental.yaml'),{'prior_pcd_file':LaunchConfiguration('pcd')}]),
        # Stagger the three lifecycle-managed groups. Starting planner_server,
        # controller_server and bt_navigator configurations simultaneously
        # makes the lifecycle managers miss their service deadlines on a busy
        # simulation host; starting each group after the previous one has had
        # time to configure keeps the same readiness contract but avoids the
        # resource spike.
        TimerAction(period=10.0,actions=[include('planner_sim_experimental.launch.py',map=LaunchConfiguration('map'))]),
        TimerAction(period=20.0,actions=[include('controller_sim_experimental.launch.py')]),
        TimerAction(period=30.0,actions=[include('navigator_sim_experimental.launch.py')]),
        Node(package='rm_sentry_sim',executable='map_marker_view.py',condition=IfCondition(LaunchConfiguration('rviz')),output='screen'),
        Node(package='rm_sentry_sim',executable='publish_prior_map.py',condition=IfCondition(LaunchConfiguration('rviz')),
             parameters=[{'pcd':LaunchConfiguration('pcd'),'use_sim_time':True}],output='screen'),
        Node(package='rm_sentry_sim',executable='sim_navigation_gate.py',condition=IfCondition(LaunchConfiguration('enable_gate')),
             parameters=[{'max_seconds':180.0,'max_distance':0.7}],output='screen'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'rviz/navigation_sim_experimental.rviz')],
             parameters=[{'use_sim_time':True}],condition=IfCondition(LaunchConfiguration('rviz')),output='screen')])
