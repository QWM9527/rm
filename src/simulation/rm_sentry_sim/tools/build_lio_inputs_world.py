#!/usr/bin/env python3
"""Create generic 3-D lidar / IMU worlds, not a Livox MID-360 emulation."""
from pathlib import Path
import xml.etree.ElementTree as ET

worlds = Path(__file__).resolve().parents[1] / 'worlds'
for suffix in ('', '_fast'):
    tree = ET.parse(worlds / f'rmul2027_sensors{suffix}.sdf')
    world = tree.getroot().find('world')
    world.set('name', 'rmul2027_lio' + suffix)
    ET.SubElement(world, 'plugin', filename='gz-sim-imu-system', name='gz::sim::systems::Imu')
    chassis = world.find("model[@name='sentry_four_wheel']/link[@name='Chassis']")
    lidar = ET.SubElement(chassis, 'sensor', name='generic_3d_lidar', type='gpu_lidar')
    for tag, val in [('pose','0 0 0.2 0 0 0'),('topic','/sim/lidar3d'),('gz_frame_id','sim_lidar3d_link'),('update_rate','5'),('always_on','true'),('visualize','false')]:
        ET.SubElement(lidar,tag).text=val
    element=ET.SubElement(lidar,'lidar'); scan=ET.SubElement(element,'scan')
    for direction, settings in [('horizontal',[('samples','180'),('resolution','1'),('min_angle','-3.14159265359'),('max_angle','3.14159265359')]),
                                ('vertical',[('samples','8'),('resolution','1'),('min_angle','-0.4'),('max_angle','0.4')])]:
        group=ET.SubElement(scan,direction)
        for tag,val in settings: ET.SubElement(group,tag).text=val
    distance=ET.SubElement(element,'range')
    for tag,val in [('min','0.35'),('max','12'),('resolution','0.01')]: ET.SubElement(distance,tag).text=val
    imu=ET.SubElement(chassis,'sensor',name='generic_imu',type='imu')
    for tag,val in [('pose','0 0 0.2 0 0 0'),('topic','/sim/imu'),('gz_frame_id','sim_imu_link'),('update_rate','100'),('always_on','true')]: ET.SubElement(imu,tag).text=val
    ET.SubElement(imu,'imu')
    ET.indent(tree.getroot()); out=worlds/f'rmul2027_lio{suffix}.sdf';tree.write(out,encoding='utf-8',xml_declaration=True)
    print('Generated',out)
