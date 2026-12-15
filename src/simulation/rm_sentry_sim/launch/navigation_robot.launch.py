"""Lightweight navigation test robot with instant logical fold feedback."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    share=Path(get_package_share_directory('rm_sentry_sim'))
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('spawn_pose',default_value='-4 -2 0.082 0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/rmul2027_assembled_physical.launch.py')),
            launch_arguments={'algorithm_only':'true','fast':'true','sensors':'true','lidar_ignore_robot':'true','mid360s_approx':'true','gui':LaunchConfiguration('gui'),'spawn_pose':LaunchConfiguration('spawn_pose'),'fold_limit_deg':'80'}.items())])
