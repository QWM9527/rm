#!/usr/bin/env python3
"""Experimental independent gimbal constraint bench, without contact or gear.

Reads the supplied USD and generates a closed-loop skeletal test. The result
is not an assembled vehicle or a validated gimbal controller.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd, UsdGeom

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('source', type=Path)
args = parser.parse_args()
stage = Usd.Stage.Open(str(args.source / 'gimbal_range.usda'))
if not stage: raise RuntimeError('Cannot open gimbal scene')
gimbal = stage.GetPrimAtPath('/World/Gimbal')
cache = UsdGeom.XformCache(); inv = cache.GetLocalToWorldTransform(gimbal).GetInverse()
config = json.loads((args.source / 'scene_config.json').read_text())

def add(parent, tag, value=None, **attrs):
    element = ET.SubElement(parent, tag, attrs)
    if value is not None: element.text = str(value)
    return element

def vec(values): return ' '.join(f'{float(v):.12g}' for v in values)

def transform(prim): return np.asarray(cache.GetLocalToWorldTransform(prim) * inv, dtype=float).T

root = ET.Element('sdf', version='1.9')
world = add(root, 'world', name='gimbal_skeleton_bench')
physics = add(world, 'physics', name='physics', type='ignored')
add(physics, 'max_step_size', 0.001); add(physics, 'real_time_factor', 1)
for filename, name in [('gz-sim-physics-system','Physics'), ('gz-sim-user-commands-system','UserCommands'), ('gz-sim-scene-broadcaster-system','SceneBroadcaster')]:
    add(world, 'plugin', filename=filename, name='gz::sim::systems::'+name)
model = add(world, 'model', name='gimbal_skeleton')
add(model, 'self_collide', 'false')
bodies = {p.GetName(): p for p in gimbal.GetChildren() if p.GetAttribute('physics:rigidBodyEnabled') and p.GetAttribute('physics:rigidBodyEnabled').Get()}
if len(bodies) != 10: raise RuntimeError(f'Expected ten bodies, found {len(bodies)}')
for name, prim in bodies.items():
    link = add(model, 'link', name=name); m = transform(prim)
    add(link, 'pose', vec([*m[:3,3], *Rotation.from_matrix(m[:3,:3]).as_euler('xyz')]))
    inertial = add(link, 'inertial'); add(inertial, 'mass', prim.GetAttribute('physics:mass').Get())
    center = prim.GetAttribute('physics:centerOfMass').Get(); q = prim.GetAttribute('physics:principalAxes').Get()
    # An all-zero USD quaternion is the source's automatic-inertia sentinel,
    # not a rotation. Identity is a provisional assumption for the test bench.
    qi = np.asarray([*q.GetImaginary(), q.GetReal()], dtype=float)
    rpy = Rotation.from_quat(qi / np.linalg.norm(qi)).as_euler('xyz') if np.linalg.norm(qi) > 1e-12 else [0,0,0]
    add(inertial, 'pose', vec([*center, *rpy]))
    inertia = add(inertial, 'inertia'); diagonal = prim.GetAttribute('physics:diagonalInertia').Get()
    for key, value in zip(('ixx','iyy','izz','ixy','ixz','iyz'), (*diagonal,0,0,0)): add(inertia, key, value)
    visual = add(link, 'visual', name='body_origin_marker'); sphere = add(add(visual,'geometry'),'sphere'); add(sphere,'radius',0.008)
# Anchor the source's Base to the bench. This is not the vehicle mounting point.
base = add(model, 'joint', name='bench_world_to_base', type='fixed')
add(base, 'parent', 'world'); add(base, 'child', 'Base')
report=[]
for spec in config['joints']:
    prim = stage.GetPrimAtPath(spec['path'])
    kind = 'prismatic' if prim.GetTypeName() == 'PhysicsPrismaticJoint' else 'revolute'
    joint = add(model, 'joint', name=spec['name'], type=kind)
    paths = [prim.GetRelationship(f'physics:body{i}').GetTargets()[0] for i in (0,1)]
    parent, child = (str(path).split('/')[-1] for path in paths)
    if parent not in bodies or child not in bodies: raise RuntimeError('Invalid joint bodies')
    add(joint, 'parent', parent); add(joint, 'child', child)
    anchors=[]
    for i, path in enumerate(paths):
        body = stage.GetPrimAtPath(path); local = np.asarray(prim.GetAttribute(f'physics:localPos{i}').Get()); m=transform(body)
        anchors.append(m[:3,:3] @ local + m[:3,3])
    error = float(np.linalg.norm(anchors[0] - anchors[1]))
    if error > 0.00005: raise RuntimeError(f'{spec["name"]}: source anchor mismatch {error} m')
    add(joint, 'pose', vec([*anchors[0], 0,0,0]), relative_to='__model__')
    parent_matrix=transform(bodies[parent]); q=prim.GetAttribute('physics:localRot0').Get(); qv=[*q.GetImaginary(),q.GetReal()]
    basis={'X':[1,0,0], 'Y':[0,1,0], 'Z':[0,0,1]}[str(prim.GetAttribute('physics:axis').Get())]
    axis=parent_matrix[:3,:3] @ Rotation.from_quat(qv).apply(basis)
    axis_sdf=add(joint,'axis');add(axis_sdf,'xyz',vec(axis),expressed_in='__model__');limit=add(axis_sdf,'limit')
    lo=float(prim.GetAttribute('physics:lowerLimit').Get());hi=float(prim.GetAttribute('physics:upperLimit').Get())
    if kind=='revolute': lo=math.radians(lo) if math.isfinite(lo) else -1e16; hi=math.radians(hi) if math.isfinite(hi) else 1e16
    add(limit,'lower',lo);add(limit,'upper',hi)
    if spec['name'] in ('FoldDrive','HeadPitch','GM6020Input'):
        stiffness=float(prim.GetAttribute('drive:angular:physics:stiffness').Get()); damping=float(prim.GetAttribute('drive:angular:physics:damping').Get()); effort=float(prim.GetAttribute('drive:angular:physics:maxForce').Get())
        dynamics=add(axis_sdf,'dynamics');add(dynamics,'spring_reference',0);add(dynamics,'spring_stiffness',stiffness);add(dynamics,'damping',damping);add(limit,'effort',effort)
    report.append({'joint':spec['name'],'source_anchor_error_m':error,'axis':axis.tolist(),'parent':parent,'child':child})
add(model, 'plugin', filename='gz-sim-joint-state-publisher-system', name='gz::sim::systems::JointStatePublisher')
package=Path(__file__).resolve().parents[1];ET.indent(root)
ET.ElementTree(root).write(package/'worlds/gimbal_skeleton_bench.sdf',encoding='utf-8',xml_declaration=True)
(package/'gimbal_preview/gimbal_skeleton_report.json').write_text(json.dumps({'scope':'Skeletal joint experiment: no collision, CAD visual, belt coupling or chassis','bodies':len(bodies),'joints':len(report),'source_joints':report,'max_source_anchor_error_m':max(x['source_anchor_error_m'] for x in report)},indent=2)+'\n')
print('Generated',len(bodies),'bodies,',len(report),'source joints; max source anchor error',max(x['source_anchor_error_m'] for x in report),'m')
