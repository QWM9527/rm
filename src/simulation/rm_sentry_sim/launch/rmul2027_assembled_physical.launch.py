"""Experimental stage-35 physical gimbal on four-wheel vehicle (Featherstone)."""
import importlib.util
import copy
import json
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition,UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, IfElseSubstitution
from launch_ros.actions import Node


def make_world(context):
    share=Path(get_package_share_directory('rm_sentry_sim'))
    fast=LaunchConfiguration('fast').perform(context)=='true'
    sensors=LaunchConfiguration('sensors').perform(context)=='true'
    stem='rmul2027_lio' if sensors else 'rmul2027_drive'
    source=share/'worlds'/(stem+('_fast' if fast else '')+'.sdf')
    tree=ET.parse(source);tree.getroot().set('version','1.11'); world=tree.getroot().find('world');world.set('name','rmul2027_assembled_physical')
    spawn=LaunchConfiguration('spawn_pose').perform(context).strip()
    if spawn:
        values=[float(v) for v in spawn.split()]
        if len(values)!=4 or not all(math.isfinite(v) for v in values):
            raise ValueError('spawn_pose must be x y z yaw (metres, radians)')
        world.find("model[@name='sentry_four_wheel']/pose").text=' '.join(map(str,[values[0],values[1],values[2],0.,0.,values[3]]))
    for uri in world.iter('uri'):
        if uri.text and not (uri.text.startswith(('/', 'model://', 'file://', 'http://', 'https://'))):
            uri.text=str((source.parent/uri.text).resolve())
    chassis=world.find("model[@name='sentry_four_wheel']/link[@name='Chassis']")
    # CAD MID-360 upper housing bounding-box center, chassis coordinates.
    # Beam origin and sensor axes remain provisional until calibrated.
    if sensors:
        chassis.find("sensor[@name='generic_3d_lidar']/pose").text='0.05575972 -0.16627114 0.15428337 0 0 0'
        if LaunchConfiguration('wide_lidar').perform(context)=='true':
            scan=chassis.find("sensor[@name='generic_3d_lidar']/lidar/scan")
            scan.find('horizontal/samples').text='360'
            scan.find('vertical/samples').text='16'
            scan.find('vertical/max_angle').text='1.0'
        if LaunchConfiguration('mid360s_approx').perform(context)=='true':
            # Regular-grid approximation, not the Livox scan pattern or timing.
            sensor=chassis.find("sensor[@name='generic_3d_lidar']")
            sensor.find('update_rate').text='10'
            scan=sensor.find('lidar/scan')
            scan.find('horizontal/samples').text='500'
            scan.find('vertical/samples').text='40'
            scan.find('vertical/min_angle').text=str(math.radians(-7))
            scan.find('vertical/max_angle').text=str(math.radians(52))
            sensor.find('lidar/range/min').text='0.1'
    assembly=json.loads((share/'assembly35/manifest.json').read_text())
    matrix=np.asarray(assembly['gimbal_to_chassis_matrix'],dtype=float)
    if matrix.shape!=(4,4) or not np.isfinite(matrix).all(): raise ValueError('Invalid assembly mount')
    for visual in list(chassis.findall('visual')): chassis.remove(visual)
    for index,item in enumerate(assembly['groups']):
        path=share/'assembly35/meshes'/item['file']
        if not path.is_file(): raise FileNotFoundError(f'Missing assembly mesh: {path}; run tools/export_assembly35.py')
        visual=ET.SubElement(chassis,'visual',name=f'assembly35_chassis_{index}')
        ET.SubElement(ET.SubElement(ET.SubElement(visual,'geometry'),'mesh'),'uri').text=str(path)
        mat=ET.SubElement(visual,'material'); color=' '.join(map(str,item['color']))+' 1'
        ET.SubElement(mat,'ambient').text=color; ET.SubElement(mat,'diffuse').text=color
    spec=importlib.util.spec_from_file_location('sim_assembly35_physics',share/'tools/assemble_physical_gimbal.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    details=module.apply(world,share,float(LaunchConfiguration('wheel_torque').perform(context)),LaunchConfiguration('roller_spin_friction').perform(context)=='true',LaunchConfiguration('roller_geometry').perform(context),LaunchConfiguration('collision_mode').perform(context))
    if LaunchConfiguration('navigation_base').perform(context)=='true':
        model=world.find("model[@name='sentry_four_wheel']")
        removed={link.get('name') for link in model.findall('link') if link.get('name','').startswith(('W1_','W2_','W3_','W4_'))}
        for link in list(model.findall('link')):
            if link.get('name') not in removed: continue
            lp=np.fromstring(link.findtext('pose',default='0 0 0 0 0 0'),sep=' ')
            for visual in link.findall('visual'):
                v=copy.deepcopy(visual);v.set('name',f"fixed_{link.get('name')}_{visual.get('name')}")
                vp=np.fromstring(v.findtext('pose',default='0 0 0 0 0 0'),sep=' ')
                rot=Rotation.from_euler('xyz',lp[3:]); xyz=lp[:3]+rot.apply(vp[:3])
                rpy=(rot*Rotation.from_euler('xyz',vp[3:])).as_euler('xyz')
                pose=v.find('pose')
                if pose is None: pose=ET.SubElement(v,'pose')
                pose.text=' '.join(map(str,[*xyz,*rpy]));chassis.append(v)
            model.remove(link)
        for joint in list(model.findall('joint')):
            if joint.findtext('parent') in removed or joint.findtext('child') in removed:model.remove(joint)
        for plugin in list(model.findall('plugin')):
            if plugin.get('name')=='rm_sentry_sim::FourWheelDriveTuned':model.remove(plugin)
        ET.SubElement(model,'plugin',filename='libnavigation_drive.so',name='rm_sentry_sim::NavigationDrive')
        for x in (-0.219791618,0.219791618):
            for y in (-0.219791618,0.219791618):
                collision=ET.SubElement(chassis,'collision',name=f'support_{x}_{y}')
                ET.SubElement(collision,'pose').text=f'{x} {y} -0.012 0 0 0'
                ET.SubElement(ET.SubElement(ET.SubElement(collision,'geometry'),'sphere'),'radius').text='0.07'
        print(f'Navigation base: removed {len(removed)} wheel and suspension links',flush=True)
    fold_limit=float(LaunchConfiguration('fold_limit_deg').perform(context))
    if not math.isfinite(fold_limit) or not 30 <= fold_limit <= 80: raise ValueError('fold_limit_deg must be between 30 and 80')
    fold_rate=float(LaunchConfiguration('fold_rate_deg_s').perform(context))
    if not math.isfinite(fold_rate) or not 1 <= fold_rate <= 2: raise ValueError('fold_rate_deg_s must be between 1 and 2')
    model=world.find("model[@name='sentry_four_wheel']")
    model.find("joint[@name='FoldDrive']/axis/limit/upper").text=str(math.radians(fold_limit))
    model.find("joint[@name='HeadPitch']/axis/limit/lower").text=str(math.radians(-fold_limit-5))
    if sensors and LaunchConfiguration('lidar_ignore_robot').perform(context)=='true':
        # Diagnostic only: camera sees robot; 3D lidar ignores all robot visuals.
        for visual in world.find("model[@name='sentry_four_wheel']").iter('visual'):
            flags=visual.find('visibility_flags')
            if flags is None:flags=ET.SubElement(visual,'visibility_flags')
            flags.text='1'
        lidar=chassis.find("sensor[@name='generic_3d_lidar']/lidar")
        ET.SubElement(lidar,'visibility_mask').text='2'
    if LaunchConfiguration('test_tunnel').perform(context)=='true':
        # Explicitly synthetic test fixture, separate from the competition arena.
        fixture=ET.SubElement(world,'model',name='synthetic_tunnel_test')
        ET.SubElement(fixture,'static').text='true'
        link=ET.SubElement(fixture,'link',name='frame')
        for name,pose,size in (
            ('roof','-4.40 -3.40 0.320 0 0 0','0.40 1.18 0.02'),
            ('side_left','-4.40 -2.85 0.155 0 0 0','0.40 0.08 0.31'),
            ('side_right','-4.40 -3.95 0.155 0 0 0','0.40 0.08 0.31')):
            for kind in ('visual','collision'):
                part=ET.SubElement(link,kind,name=name);ET.SubElement(part,'pose').text=pose
                ET.SubElement(ET.SubElement(ET.SubElement(part,'geometry'),'box'),'size').text=size
    if LaunchConfiguration('test_tunnel_no_lidar').perform(context)=='true':
        if not sensors or LaunchConfiguration('test_tunnel').perform(context)!='true':
            raise ValueError('test_tunnel_no_lidar requires sensors and the isolated synthetic fixture')
        for name in ('sim_planar_lidar','generic_3d_lidar','generic_imu'):
            sensor=chassis.find(f"sensor[@name='{name}']")
            if sensor is None:raise RuntimeError(f'Missing synthetic test sensor {name}')
            chassis.remove(sensor)
    if LaunchConfiguration('algorithm_only').perform(context)=='true':
        model=world.find("model[@name='sentry_four_wheel']")
        for link in list(model.findall('link')):
            if link is not chassis:model.remove(link)
        for joint in list(model.findall('joint')):model.remove(joint)
        for plugin in list(model.findall('plugin')):
            if 'OdometryPublisher' not in plugin.get('name',''):model.remove(plugin)
        for part in list(chassis):
            if part.tag in ('visual','collision','inertial'):chassis.remove(part)
        inertial=ET.SubElement(chassis,'inertial');ET.SubElement(inertial,'mass').text='10'
        inertia=ET.SubElement(inertial,'inertia')
        for key,value in [('ixx','.3'),('iyy','.3'),('izz','.6'),('ixy','0'),('ixz','0'),('iyz','0')]:ET.SubElement(inertia,key).text=value
        ET.SubElement(chassis,'gravity').text='false'
        for kind in ('visual','collision'):
            part=ET.SubElement(chassis,kind,name='navigation_body')
            ET.SubElement(part,'pose').text='0 0 0.04 0 0 0'
            ET.SubElement(ET.SubElement(ET.SubElement(part,'geometry'),'box'),'size').text='0.60 0.60 0.18'
            if kind=='visual':
                mat=ET.SubElement(part,'material')
                ET.SubElement(mat,'ambient').text='0.1 0.35 0.8 1'
                ET.SubElement(mat,'diffuse').text='0.1 0.35 0.8 1'
                ET.SubElement(part,'visibility_flags').text='1'
        ET.SubElement(model,'plugin',filename='libnavigation_drive.so',name='rm_sentry_sim::NavigationDrive')
        print('Algorithm-only robot: one rigid link, no wheels, suspension or gimbal dynamics',flush=True)
    print('Experimental physical assembly:',details,flush=True)
    with tempfile.NamedTemporaryFile(prefix='rm_gimbal_motion_',suffix='.sdf',delete=False) as tmp:
        tree.write(tmp,encoding='utf-8',xml_declaration=True);world_path=tmp.name
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py')),
        launch_arguments={'gz_args':[('-r --physics-engine gz-physics-bullet-featherstone-plugin ' if LaunchConfiguration('gui').perform(context)=='true' else '-s -r --physics-engine gz-physics-bullet-featherstone-plugin '),world_path], 'on_exit_shutdown':'true'}.items())
    return [gazebo]


def generate_launch_description():
    clock_topic=IfElseSubstitution(LaunchConfiguration('algorithm_only'),
        if_value='/sim/navigation_clock',else_value='/world/rmul2027_assembled_physical/clock')
    return LaunchDescription([
        DeclareLaunchArgument('algorithm_only',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('fast',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('fold_limit_deg',default_value='30',description='Experimental simulation fold limit, 30–80 deg'),
        DeclareLaunchArgument('fold_rate_deg_s',default_value='1',description='Simulation fold setpoint rate, 1–2 degrees/s'),
        DeclareLaunchArgument('gui',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('spawn_pose',default_value='',description='Optional x y z yaw spawn pose in the unchanged simulated world'),
        DeclareLaunchArgument('sensors',default_value='false',choices=['true','false'],description='Enable experimental chassis lidar and IMU'),
        DeclareLaunchArgument('lidar_ignore_robot',default_value='false',choices=['true','false'],description='Diagnostic: hide robot geometry from 3D lidar only'),
        DeclareLaunchArgument('wide_lidar',default_value='false',choices=['true','false'],description='Experimental 360x16 wider-FOV generic lidar'),
        DeclareLaunchArgument('mid360s_approx',default_value='false',choices=['true','false'],description='Generic 500x40 lidar at 10 Hz, approximate Mid-360S FOV and point rate'),
        DeclareLaunchArgument('navigation_base',default_value='false',choices=['true','false'],description='Experimental simplified rigid omnidirectional base; not wheel dynamics'),
        DeclareLaunchArgument('test_tunnel',default_value='false',choices=['true','false'],description='Add an isolated synthetic tunnel fixture with 0.31m ceiling'),
        DeclareLaunchArgument('test_tunnel_no_lidar',default_value='false',choices=['true','false'],description='Disable sensors in the synthetic FSM fixture only; no obstacle detection'),
        DeclareLaunchArgument('wheel_torque',default_value='3.0',description='Experimental simulated wheel torque limit in N m (max 10)'),
        DeclareLaunchArgument('roller_spin_friction',default_value='true',choices=['true','false'],description='Experimental Bullet roller contact torsional friction'),
        DeclareLaunchArgument('roller_geometry',default_value='sphere',choices=['mesh','sphere'],description='Experimental roller collision approximation'),
        DeclareLaunchArgument('collision_mode',default_value='source_boxes',choices=['none','gimbal_boxes','source_boxes'],description='Experimental conservative box collision approximation'),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',os.path.join(get_package_prefix('rm_sentry_sim'),'lib')),
        OpaqueFunction(function=make_world),
        Node(package='rm_sentry_sim',executable='algorithm_gimbal.py',condition=IfCondition(LaunchConfiguration('algorithm_only')),parameters=[{'use_sim_time':True}]),
        Node(package='rm_sentry_sim',executable='gimbal_physical_controller.py',output='screen',condition=UnlessCondition(LaunchConfiguration('algorithm_only')),
             additional_env={'RM_SIM_FOLD_LIMIT_DEG':LaunchConfiguration('fold_limit_deg'), 'RM_SIM_FOLD_RATE_DEG_S':LaunchConfiguration('fold_rate_deg_s')}),
        Node(package='ros_gz_bridge',executable='parameter_bridge',output='screen',arguments=[
            '/sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/sim/gimbal_pose_deg@geometry_msgs/msg/Vector3]gz.msgs.Vector3d',
            '/sim/gimbal_state_deg@geometry_msgs/msg/Vector3[gz.msgs.Vector3d',
            [clock_topic,'@rosgraph_msgs/msg/Clock[gz.msgs.Clock']],
            remappings=[(clock_topic,'/clock')]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',output='screen',
             condition=IfCondition(LaunchConfiguration('sensors')),arguments=[
                 '/sim/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                 '/sim/lidar3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                 '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                 '/sim/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                 '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']),
        *[Node(package='tf2_ros',executable='static_transform_publisher',output='screen',
               condition=IfCondition(LaunchConfiguration('sensors')),
               arguments=['--x',x,'--y',y,'--z',z,'--frame-id','sim_base_link','--child-frame-id',child])
          for child,x,y,z in (('sim_laser_link','0','0','0.2'),
                              ('sim_lidar3d_link','0.05575972','-0.16627114','0.15428337'),
                              ('sim_imu_link','0','0','0.2'))],
        Node(package='rm_sentry_sim',executable='lio_cloud_adapter.py',output='screen',
             condition=IfCondition(LaunchConfiguration('sensors')))])
