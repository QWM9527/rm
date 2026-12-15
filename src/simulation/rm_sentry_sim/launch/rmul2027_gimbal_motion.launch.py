"""Drive the chassis and preview an ideal, non-physical gimbal linkage."""
import json
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_world(context):
    share=Path(get_package_share_directory('rm_sentry_sim'))
    fast=LaunchConfiguration('fast').perform(context)=='true'
    mount_z=float(LaunchConfiguration('mount_z').perform(context))
    if not math.isfinite(mount_z): raise ValueError('mount_z must be finite')
    sensors=LaunchConfiguration('sensors').perform(context)=='true'
    stem='rmul2027_lio' if sensors else 'rmul2027_drive'
    source=share/'worlds'/(stem+('_fast' if fast else '')+'.sdf')
    tree=ET.parse(source); world=tree.getroot().find('world');world.set('name','rmul2027_gimbal_motion')
    for uri in world.iter('uri'):
        if uri.text and not (uri.text.startswith(('/', 'model://', 'file://', 'http://', 'https://'))):
            uri.text=str((source.parent/uri.text).resolve())
    chassis=world.find("model[@name='sentry_four_wheel']/link[@name='Chassis']")
    manifest=json.loads((share/'gimbal_preview/parts_manifest.json').read_text())
    for index,item in enumerate(manifest['groups']):
        path=share/'gimbal_preview/parts'/item['file']
        if not path.is_file(): raise FileNotFoundError(f'Missing gimbal part: {path}')
        visual=ET.SubElement(chassis,'visual',name=f'animated_gimbal_{index}')
        ET.SubElement(visual,'pose').text=f'0 0 {mount_z} 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(visual,'geometry'),'mesh'),'uri').text=str(path)
        mat=ET.SubElement(visual,'material'); color=' '.join(map(str,item['color']))+' 1'
        ET.SubElement(mat,'ambient').text=color;ET.SubElement(mat,'diffuse').text=color
    model=world.find("model[@name='sentry_four_wheel']")
    ET.SubElement(model,'plugin',filename='libgimbal_visual.so',name='rm_sentry_sim::GimbalVisual')
    with tempfile.NamedTemporaryFile(prefix='rm_gimbal_motion_',suffix='.sdf',delete=False) as tmp:
        tree.write(tmp,encoding='utf-8',xml_declaration=True);world_path=tmp.name
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py')),
        launch_arguments={'gz_args':[('-r ' if LaunchConfiguration('gui').perform(context)=='true' else '-s -r '),world_path], 'on_exit_shutdown':'true'}.items())
    return [gazebo]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fast',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('gui',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('sensors',default_value='false',choices=['true','false'],description='Enable experimental chassis lidar and IMU'),
        DeclareLaunchArgument('mount_z',default_value='0.0',description='Provisional mount height in chassis coordinates (m)'),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',os.path.join(get_package_prefix('rm_sentry_sim'),'lib')),
        OpaqueFunction(function=make_world),
        Node(package='rm_sentry_sim',executable='gimbal_visual_controller.py',output='screen',
             additional_env={'RM_GIMBAL_MOUNT_Z':LaunchConfiguration('mount_z')}),
        Node(package='ros_gz_bridge',executable='parameter_bridge',output='screen',arguments=[
            '/sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/sim/gimbal_pose_deg@geometry_msgs/msg/Vector3]gz.msgs.Vector3d',
            '/sim/gimbal_state_deg@geometry_msgs/msg/Vector3[gz.msgs.Vector3d',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        Node(package='ros_gz_bridge',executable='parameter_bridge',output='screen',
             condition=IfCondition(LaunchConfiguration('sensors')),arguments=[
                 '/sim/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                 '/sim/lidar3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                 '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                 '/sim/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                 '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']),
        *[Node(package='tf2_ros',executable='static_transform_publisher',output='screen',
               condition=IfCondition(LaunchConfiguration('sensors')),
               arguments=['--x','0','--y','0','--z','0.2','--frame-id','sim_base_link','--child-frame-id',child])
          for child in ('sim_laser_link','sim_lidar3d_link','sim_imu_link')],
        Node(package='rm_sentry_sim',executable='lio_cloud_adapter.py',output='screen',
             condition=IfCondition(LaunchConfiguration('sensors')))])
