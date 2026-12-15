#!/usr/bin/env python3
"""Create an experimental Gazebo single-wheel bench from neutral handoff data."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull
import xml.etree.ElementTree as ET

p = argparse.ArgumentParser()
p.add_argument('source', type=Path)
p.add_argument('destination', type=Path)
a = p.parse_args()
d = json.loads((a.source / 'mechanism_data.json').read_text())
meshdir = a.destination / 'meshes'
meshdir.mkdir(parents=True, exist_ok=True)

def add(parent, tag, value=None, **kwargs):
    node = ET.SubElement(parent, tag, kwargs)
    if value is not None:
        node.text = str(value)
    return node

def vec(values):
    return ' '.join(f'{v:.9g}' for v in values)

def export_mesh(src, dst, collision=False):
    vertices, triangles = [], []
    with src.open() as f:
        for line in f:
            if line.startswith('v '):
                vertices.append([float(x) for x in line.split()[1:4]])
            elif line.startswith('f '):
                face = [int(x.split('/')[0]) - 1 for x in line.split()[1:]]
                for i in range(1, len(face)-1):
                    triangles.append([face[0], face[i], face[i+1]])
    v = np.array(vertices)
    tri = np.array(triangles, dtype=int)
    if collision:
        hull = ConvexHull(v)
        tri = hull.simplices.copy()
        directions = np.cross(v[tri[:, 1]] - v[tri[:, 0]], v[tri[:, 2]] - v[tri[:, 0]])
        inverted = np.einsum('ij,ij->i', directions, hull.equations[:, :3]) < 0
        tri[inverted] = tri[inverted][:, [0, 2, 1]]
    normal = np.cross(v[tri[:, 1]] - v[tri[:, 0]], v[tri[:, 2]] - v[tri[:, 0]])
    accum = np.zeros_like(v)
    for i in range(3):
        np.add.at(accum, tri[:, i], normal)
    length = np.linalg.norm(accum, axis=1)
    accum /= np.where(length > 0, length, 1)[:, None]
    with dst.open('w') as f:
        for row in v: f.write('v %.8g %.8g %.8g\n' % tuple(row))
        for row in accum: f.write('vn %.8g %.8g %.8g\n' % tuple(row))
        for row in tri + 1: f.write('f %d//%d %d//%d %d//%d\n' % (row[0],row[0],row[1],row[1],row[2],row[2]))

root = ET.Element('sdf', version='1.9')
world = add(root, 'world', name='single_wheel_bench')
physics = add(world, 'physics', name='physics', type='ignored')
add(physics, 'max_step_size', 0.001); add(physics, 'real_time_factor', 1)
for file, name in [('gz-sim-physics-system','Physics'),('gz-sim-user-commands-system','UserCommands'),('gz-sim-scene-broadcaster-system','SceneBroadcaster'),('gz-sim-joint-state-publisher-system','JointStatePublisher')]:
    if name != 'JointStatePublisher': add(world, 'plugin', filename=file, name='gz::sim::systems::'+name)
add(world, 'plugin', filename='gz-sim-apply-link-wrench-system', name='gz::sim::systems::ApplyLinkWrench')
light = add(world, 'light', name='sun', type='directional'); add(light,'pose','0 0 10 0 0 0'); add(light,'diffuse','0.8 0.8 0.8 1'); add(light,'direction','-0.5 0.1 -0.9')
ground = add(world,'model',name='ground'); add(ground,'static','true'); link=add(ground,'link',name='ground')
for tag in ('collision','visual'):
    geo=add(add(link,tag,name=tag),'geometry'); box=add(geo,'box'); add(box,'size','1.6 1.6 0.04')
    add(link.find(tag),'pose','0 0 -0.02 0 0 0')
model=add(world,'model',name='single_wheel')
add(model,'self_collide','false')
for b in d['bodies']:
    link=add(model,'link',name=b['name'])
    m=np.asarray(b['world_from_body']); rpy=Rotation.from_matrix(m[:3,:3]).as_euler('xyz')
    add(link,'pose',vec([*m[:3,3],*rpy]))
    inertial=add(link,'inertial'); add(inertial,'mass',b['mass_kg']); add(inertial,'pose',vec([*b['center_of_mass_body_m'],0,0,0]))
    inertia=add(inertial,'inertia'); diag=b['diagonal_inertia_kg_m2']
    for key, value in zip(['ixx','iyy','izz','ixy','ixz','iyz'],[*diag,0,0,0]): add(inertia,key,value)
    for i, mesh in enumerate(b.get('meshes',[])):
        src=a.source / mesh['file']; dst=meshdir / src.name; export_mesh(src,dst)
        vis=add(link,'visual',name='visual_'+str(i)); geo=add(add(vis,'geometry'),'mesh'); add(geo,'uri','../single_wheel/meshes/'+src.name)
        color=vec([*mesh['diffuse_color_linear_rgb'],1]); material=add(vis,'material'); add(material,'ambient',color); add(material,'diffuse',color)
        if mesh.get('collision_enabled'):
            collision_name = src.stem + '_collision.obj'; export_mesh(src, meshdir / collision_name, collision=True)
            collision=add(link,'collision',name='collision_'+str(i)); geo=add(add(collision,'geometry'),'mesh'); add(geo,'uri','../single_wheel/meshes/'+collision_name)
            surface=add(collision,'surface'); friction=add(surface,'friction'); ode=add(friction,'ode'); add(ode,'mu',0.7); add(ode,'mu2',0.7)
for j in d['joints']:
    kind={'PhysicsFixedJoint':'fixed','PhysicsPrismaticJoint':'prismatic','PhysicsRevoluteJoint':'revolute'}[j['type']]
    joint=add(model,'joint',name=j['name'],type=kind)
    add(joint,'parent',j['parent'].split('/')[-1] if j['parent'] else 'world'); add(joint,'child',j['child'].split('/')[-1])
    add(joint,'pose',vec([*j['anchor_world_m'],0,0,0]),relative_to='__model__')
    if kind != 'fixed':
        axis=add(joint,'axis'); add(axis,'xyz',vec(j['axis_world']),expressed_in='__model__')
        limit=add(axis,'limit'); raw=j['source_raw_attributes']
        if kind=='prismatic':
            add(limit,'lower',raw['physics:lowerLimit']); add(limit,'upper',raw['physics:upperLimit'])
        else: add(limit,'lower','-1e16'); add(limit,'upper','1e16')
        if j['name']=='W1_Suspension':
            dynamics=add(axis,'dynamics'); add(dynamics,'spring_reference',0); add(dynamics,'spring_stiffness',4000); add(dynamics,'damping',80)
add(model,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
controller = add(model,'plugin',filename='gz-sim-joint-controller-system',name='gz::sim::systems::JointController')
for key,value in [('joint_name','W1_Wheel'),('use_force_commands','true'),('p_gain','1.0'),('i_gain','0'),('d_gain','0'),('cmd_min','-0.3'),('cmd_max','0.3')]:
    add(controller,key,value)
ET.indent(root)
ET.ElementTree(root).write(a.destination.parent / 'worlds/single_wheel_bench.sdf',encoding='utf-8',xml_declaration=True)
world.set('name', 'single_wheel_cycle')
model.remove(controller)
add(model,'plugin',filename='libsingle_wheel_cycle.so',name='rm_sentry_sim::SingleWheelCycle')
ET.ElementTree(root).write(a.destination.parent / 'worlds/single_wheel_cycle.sdf',encoding='utf-8',xml_declaration=True)
model.remove(model.find("plugin[@name='rm_sentry_sim::SingleWheelCycle']"))
model.append(controller)
world.set('name', 'single_wheel_lifted')
fixture_limits = model.find("joint[@name='FixtureLift']/axis/limit")
fixture_limits.find('lower').text = '0.04'
fixture_limits.find('upper').text = '0.04'
ET.ElementTree(root).write(a.destination.parent / 'worlds/single_wheel_lifted.sdf',encoding='utf-8',xml_declaration=True)
print('Exported',len(d['bodies']),'bodies and',len(d['joints']),'joints')
