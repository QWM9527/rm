#!/usr/bin/env python3
"""Create isolated experimental lidar + ground-truth odometry worlds."""
from pathlib import Path
import xml.etree.ElementTree as ET

worlds = Path(__file__).resolve().parents[1] / 'worlds'
for suffix in ('', '_fast'):
    tree = ET.parse(worlds / f'rmul2027_drive{suffix}.sdf')
    world = tree.getroot().find('world')
    world.set('name', 'rmul2027_sensors' + suffix)
    sensor_system = ET.SubElement(world, 'plugin', filename='gz-sim-sensors-system', name='gz::sim::systems::Sensors')
    ET.SubElement(sensor_system, 'render_engine').text = 'ogre2'
    model = world.find("model[@name='sentry_four_wheel']")
    chassis = model.find("link[@name='Chassis']")
    sensor = ET.SubElement(chassis, 'sensor', name='sim_planar_lidar', type='gpu_lidar')
    for name, value in [('pose','0 0 0.2 0 0 0'),('topic','/sim/scan'),('gz_frame_id','sim_laser_link'),('update_rate','5'),('always_on','true'),('visualize','false')]:
        ET.SubElement(sensor,name).text=value
    lidar=ET.SubElement(sensor,'lidar'); scan=ET.SubElement(lidar,'scan'); horizontal=ET.SubElement(scan,'horizontal')
    for name,value in [('samples','360'),('resolution','1'),('min_angle','-3.14159265359'),('max_angle','3.14159265359')]: ET.SubElement(horizontal,name).text=value
    distance=ET.SubElement(lidar,'range')
    for name,value in [('min','0.35'),('max','12.0'),('resolution','0.01')]: ET.SubElement(distance,name).text=value
    odom=ET.SubElement(model,'plugin',filename='gz-sim-odometry-publisher-system',name='gz::sim::systems::OdometryPublisher')
    for name,value in [('odom_frame','sim_odom'),('robot_base_frame','sim_base_link'),('odom_publish_frequency','20'),('odom_topic','/sim/ground_truth/odom'),('tf_topic','/tf'),('dimensions','3')]: ET.SubElement(odom,name).text=value
    ET.indent(tree.getroot()); tree.write(worlds/f'rmul2027_sensors{suffix}.sdf',encoding='utf-8',xml_declaration=True)
    print('Generated',worlds/f'rmul2027_sensors{suffix}.sdf')
