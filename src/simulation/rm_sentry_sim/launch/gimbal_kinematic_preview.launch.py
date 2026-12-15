"""Show one ideal gimbal pose; no dynamics, contact or vehicle assembly."""
import importlib.util
import json
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from scipy.spatial.transform import Rotation


def create_world(context):
    share=Path(get_package_share_directory('rm_sentry_sim'))
    spec=importlib.util.spec_from_file_location('sim_gimbal_kinematics',share/'tools/gimbal_kinematics.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    yaw=float(LaunchConfiguration('yaw').perform(context))
    fold=float(LaunchConfiguration('fold').perform(context))
    beta=float(LaunchConfiguration('beta').perform(context))
    transforms=module.GimbalKinematics(share/'gimbal_preview/gimbal_kinematics.json').solve(yaw,fold,beta)
    manifest=json.loads((share/'gimbal_preview/parts_manifest.json').read_text())
    root=ET.Element('sdf',version='1.9');world=ET.SubElement(root,'world',name='gimbal_kinematic_preview')
    for filename,name in [('gz-sim-physics-system','Physics'),('gz-sim-user-commands-system','UserCommands'),('gz-sim-scene-broadcaster-system','SceneBroadcaster')]:
        ET.SubElement(world,'plugin',filename=filename,name='gz::sim::systems::'+name)
    light=ET.SubElement(world,'light',name='sun',type='directional')
    ET.SubElement(light,'pose').text='0 0 5 0 0 0';ET.SubElement(light,'diffuse').text='0.8 0.8 0.8 1';ET.SubElement(light,'direction').text='-0.5 0.1 -0.9'
    groups={}
    for item in manifest['groups']:groups.setdefault(item['body'],[]).append(item)
    for name,items in groups.items():
        model=ET.SubElement(world,'model',name='gimbal_'+name);ET.SubElement(model,'static').text='true'
        h=transforms[name];rpy=Rotation.from_matrix(h[:3,:3]).as_euler('xyz')
        ET.SubElement(model,'pose').text=' '.join(f'{x:.12g}' for x in [*h[:3,3],*rpy])
        link=ET.SubElement(model,'link',name='visual_only')
        for i,item in enumerate(items):
            visual=ET.SubElement(link,'visual',name=f'part_{i}');mesh=ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
            path=share/'gimbal_preview/parts'/item['file']
            if not path.is_file():raise FileNotFoundError(f'Missing generated gimbal part: {path}')
            ET.SubElement(mesh,'uri').text=str(path)
            color=' '.join(map(str,item['color']))+' 1';mat=ET.SubElement(visual,'material')
            ET.SubElement(mat,'ambient').text=color;ET.SubElement(mat,'diffuse').text=color
    with tempfile.NamedTemporaryFile(prefix='rm_gimbal_pose_',suffix='.sdf',delete=False) as tmp:
        ET.ElementTree(root).write(tmp,encoding='utf-8',xml_declaration=True);world_path=tmp.name
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py')),
        launch_arguments={'gz_args':['-r ',world_path]}.items())
    return [gazebo]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('yaw',default_value='0',description='Yaw in degrees, -5 to 5'),
        DeclareLaunchArgument('fold',default_value='0',description='Fold angle in degrees, 0 to 30'),
        DeclareLaunchArgument('beta',default_value='0',description='Elevation in degrees, -5 to 5'),
        OpaqueFunction(function=create_world)])
