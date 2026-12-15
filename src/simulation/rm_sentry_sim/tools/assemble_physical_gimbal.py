#!/usr/bin/env python3
"""Compose an experimental stage-35 tree gimbal into a stage-35 car SDF.

Uses Bullet Featherstone mimic constraints and a compliant GasArm surrogate.
The 30 N m diagnostic actuators and 50 kN/m closure are uncalibrated. This is
not an exact physical representation, and gimbal CAD collision is absent.
"""
import copy
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def vec(values):return ' '.join(f'{float(x):.12g}' for x in values)

def pose_matrix(text):
    v=np.array([float(x) for x in text.split()]);h=np.eye(4)
    if v.size!=6:raise ValueError('expected xyz rpy')
    h[:3,3]=v[:3];h[:3,:3]=Rotation.from_euler('xyz',v[3:]).as_matrix();return h

def controller(model,joint,topic,p,i,d,cap):
    node=ET.SubElement(model,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
    for key,val in [('joint_name',joint),('topic',topic),('p_gain',p),('i_gain',i),('d_gain',d),('cmd_max',cap),('cmd_min',-cap),('i_max',cap),('i_min',-cap)]:ET.SubElement(node,key).text=str(val)


def apply(world,share,wheel_torque=3.0,roller_spin_friction=True,roller_geometry="mesh",collision_mode="none"):
    share=Path(share);model=world.find("model[@name='sentry_four_wheel']");chassis=model.find("link[@name='Chassis']")
    bench=ET.parse(share/'assembly35/gimbal_slider_tree_diagnostic_bench.sdf').find(".//model[@name='stage35_gimbal']")
    mount=np.asarray(json.loads((share/'assembly35/manifest.json').read_text())['gimbal_to_chassis_matrix'],dtype=float)
    if not math.isfinite(wheel_torque) or not (0<wheel_torque<=10):raise ValueError('wheel torque must be within 0–10 N m')
    drive=next((x for x in model.findall('plugin') if x.get('name')=='rm_sentry_sim::FourWheelDrive'),None)
    if drive is None:raise RuntimeError('Missing four-wheel drive plugin')
    drive.set('filename','libfour_wheel_drive_tuned.so');drive.set('name','rm_sentry_sim::FourWheelDriveTuned')
    ET.SubElement(drive,'max_wheel_torque').text=str(wheel_torque)
    if roller_geometry not in ('mesh','sphere'):raise ValueError('Unknown roller geometry')
    if roller_geometry=='sphere':
        count=0
        for link in model.findall('link'):
            if '_Roller_' not in link.get('name',''):continue
            for collision in link.findall('collision'):
                geometry=collision.find('geometry');mesh=geometry.find('mesh') if geometry is not None else None
                if mesh is None:continue
                path=Path(mesh.findtext('uri'))
                if not path.is_file():raise FileNotFoundError(path)
                with path.open() as f:verts=np.array([list(map(float,line.split()[1:4])) for line in f if line.startswith('v ')])
                if verts.ndim!=2 or verts.shape[1]!=3 or not np.isfinite(verts).all():raise ValueError(f'Invalid roller mesh {path}')
                low=verts.min(axis=0);high=verts.max(axis=0);center=(low+high)/2.;radius=float(np.cbrt(np.prod(high-low))/2.)
                if not (0.005<radius<0.03):raise ValueError(f'Unexpected roller radius {radius} m: {path}')
                pose=collision.find('pose')
                if pose is None:pose=ET.SubElement(collision,'pose')
                pose.text=vec([*center,0,0,0]);geometry.remove(mesh);ET.SubElement(ET.SubElement(geometry,'sphere'),'radius').text=f'{radius:.12g}';count+=1
        if count!=88:raise RuntimeError(f'Expected 88 roller contacts, found {count}')
    if not roller_spin_friction:
        changed=0
        for link in model.findall('link'):
            if '_Roller_' not in link.get('name',''):continue
            for collision in link.findall('collision'):
                friction=collision.find('surface/friction')
                if friction is None:continue
                torsional=friction.find('torsional')
                if torsional is None:torsional=ET.SubElement(friction,'torsional')
                coefficient=torsional.find('coefficient')
                if coefficient is None:coefficient=ET.SubElement(torsional,'coefficient')
                coefficient.text='0';changed+=1
        if changed!=88:raise RuntimeError(f'Expected 88 roller contacts, found {changed}')
    old=chassis.find('inertial');chassis.remove(old);chassis.insert(0,copy.deepcopy(bench.find("link[@name='Chassis']/inertial")))
    meta=json.loads((share/'gimbal_preview/gimbal_kinematics.json').read_text());mapping={k:v.rsplit('/',1)[-1] for k,v in meta['bodies'].items()}
    groups=json.loads((share/'gimbal_preview/parts_manifest.json').read_text())['groups']
    used=set()
    for body_name in mapping.values():
        if body_name=='Base':continue
        source=bench.find(f"link[@name='{body_name}']")
        if source is None:raise RuntimeError(f'No physical gimbal body {body_name}')
        link=copy.deepcopy(source)
        for visual in list(link.findall('visual')):link.remove(visual)
        link_transform=pose_matrix(link.findtext('pose'));mesh_to_link=np.linalg.inv(link_transform)@mount
        rpy=Rotation.from_matrix(mesh_to_link[:3,:3]).as_euler('xyz')
        for i,item in enumerate(groups):
            if mapping[item['body']]!=body_name:continue
            file=share/'gimbal_preview/parts'/item['file']
            if not file.is_file():raise FileNotFoundError(file)
            visual=ET.SubElement(link,'visual',name=f'physical_gimbal_{i}');ET.SubElement(visual,'pose').text=vec([*mesh_to_link[:3,3],*rpy])
            ET.SubElement(ET.SubElement(ET.SubElement(visual,'geometry'),'mesh'),'uri').text=str(file)
            mat=ET.SubElement(visual,'material');c=vec([*item['color'],1]);ET.SubElement(mat,'ambient').text=c;ET.SubElement(mat,'diffuse').text=c
            used.add(item['body'])
        model.append(link)
    if used != set(mapping)-{'G04'}:raise RuntimeError(f'Missing physical visual body: {set(mapping)-used}')
    if collision_mode not in ('none','gimbal_boxes','source_boxes'):raise ValueError('Unknown collision mode')
    if collision_mode!='none':
        collision_data=json.loads((share/'assembly35/collision_boxes.json').read_text())
        if collision_data['source_scene_sha256']!=json.loads((share/'assembly35/manifest.json').read_text())['scene_sha256']:
            raise ValueError('Collision data and assembly source do not match')
        if collision_mode=='source_boxes':
            for old in list(chassis.findall('collision')):chassis.remove(old)
        inserted=0
        for index,item in enumerate(collision_data['shapes']):
            if collision_mode=='gimbal_boxes' and item['body']=='Chassis':continue
            body=model.find(f"link[@name='{item['body']}']")
            if body is None:raise RuntimeError(f"Missing collision link {item['body']}")
            collision=ET.SubElement(body,'collision',name=f'stage35_box_{index}')
            ET.SubElement(collision,'pose').text=vec([*item['xyz'],*item['rpy']])
            ET.SubElement(ET.SubElement(ET.SubElement(collision,'geometry'),'box'),'size').text=vec(item['size'])
            inserted+=1
        expected=148 if collision_mode=='gimbal_boxes' else 167
        if inserted!=expected:raise RuntimeError(f'Unexpected collision count {inserted}')
    for source in bench.findall('joint'):

        if source.get('name')=='world_to_chassis':continue
        joint=copy.deepcopy(source)
        if joint.get('name') in ('GM6020Input','Yaw2Output'):
            joint.find('axis/limit/lower').text=str(-math.radians(5))
            joint.find('axis/limit/upper').text=str(math.radians(5))
        if joint.get('name')=='HeadPitch':
            joint.find('axis/limit/lower').text=str(-math.radians(35))
            joint.find('axis/limit/upper').text=str(math.radians(5))
        model.append(joint)
    for plugin in bench.findall('plugin'):
        if plugin.get('name')=='rm_sentry_sim::GimbalSoftSlider':model.append(copy.deepcopy(plugin))
    # Purely numerical diagnostic tuning. These are not validated motor limits.
    controller(model,'FoldDrive','/sim/gimbal_actuator/fold',80,30,3,30)
    controller(model,'HeadPitch','/sim/gimbal_actuator/head',30,10,1.2,10)
    controller(model,'GM6020Input','/sim/gimbal_actuator/yaw',5,2,0.15,2)
    return {'links':len(model.findall('link')),'joints':len(model.findall('joint')),
            'mass_kg':sum(float(l.findtext('inertial/mass','0')) for l in model.findall('link'))}
