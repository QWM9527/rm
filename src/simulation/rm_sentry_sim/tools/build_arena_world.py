#!/usr/bin/env python3
"""Combine the existing Gazebo arena and four-wheel drive worlds."""
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

worlds = Path(__file__).resolve().parents[1] / 'worlds'
drive = ET.parse(worlds / 'four_wheel_drive.sdf')
world = drive.getroot().find('world')
world.set('name', 'rmul2027_drive')
ground = world.find("model[@name='ground']")
if ground is None:
    raise RuntimeError('Missing test ground')
world.remove(ground)
arena = ET.parse(worlds / 'rmul2027_preview.sdf').getroot().find("world/model[@name='rmul2027_arena']")
if arena is None:
    raise RuntimeError('Missing arena model')
world.append(copy.deepcopy(arena))
robot = world.find("model[@name='sentry_four_wheel']")
if robot is None:
    raise RuntimeError('Missing four-wheel robot')
# Same starting pose used by the supplied Isaac Sim scene.
robot.find('pose').text = '-4 -2 0.082 0 0 0'
ET.indent(drive.getroot())
drive.write(worlds / 'rmul2027_drive.sdf', encoding='utf-8', xml_declaration=True)
print('Created RMUL 2027 drive world')
