"""Run a bounded FSM test in the isolated known-empty synthetic fixture only."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,IncludeLaunchDescription,RegisterEventHandler,Shutdown,TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID')!='96' or os.environ.get('GZ_PARTITION')!='rm_tunnel_isolated':
        raise RuntimeError('Synthetic fixture test requires ROS_DOMAIN_ID=96 and GZ_PARTITION=rm_tunnel_isolated')
    share=Path(get_package_share_directory('rm_sentry_sim'))
    probe=ExecuteProcess(cmd=['python3',str(share/'tools/test_synthetic_tunnel_fsm.py')],output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='false',choices=['true','false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/rmul2027_assembled_physical.launch.py')),
            launch_arguments={'fast':'true','sensors':'true','gui':LaunchConfiguration('gui'),'lidar_ignore_robot':'true',
                              'test_tunnel':'true','test_tunnel_no_lidar':'true','fold_limit_deg':'80','fold_rate_deg_s':'2',
                              'spawn_pose':'-5.20 -3.40 0.082 0'}.items()),
        Node(package='rm_sentry_sim',executable='sim_velocity_odom.py',output='screen'),
        Node(package='rm_sentry_sim',executable='tunnel_gimbal_adapter.py',output='screen',
             remappings=[('/sim/tunnel_mechanics','/sentry/tunnel_state')],parameters=[{'use_sim_time':True,'safe_yaw_deg':4.0}]),
        Node(package='rm_sentry_control',executable='safety_supervisor',output='screen',
             remappings=[('chassis/feedback','/sim/nav_odom')],parameters=[{'use_sim_time':True,'stage_timeout':600.0,'moving_fold':False}]),
        RegisterEventHandler(OnProcessExit(target_action=probe,on_exit=[Shutdown(reason='Synthetic tunnel probe completed')])),
        TimerAction(period=10.,actions=[probe])])
