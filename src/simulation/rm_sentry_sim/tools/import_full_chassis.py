#!/usr/bin/env python3
"""Rebuild the source USD rigid-body and joint graph as a Gazebo SDF test rig.

Usage: import_full_chassis.py EXTRACTED_05_ARENA_TELEOP_DIR PACKAGE_DIR
Requires OpenUSD, numpy and scipy. Output is experimental, not calibrated.
"""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from pxr import Usd, UsdGeom, UsdShade

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('source',type=Path)
parser.add_argument('package',type=Path)
args=parser.parse_args()
stage=Usd.Stage.Open(str(args.source/'arena_chassis.usda'))
if not stage: raise RuntimeError('Cannot open source scene')
robot=stage.GetPrimAtPath('/World/Robot')
cache=UsdGeom.XformCache()
robot_inv=cache.GetLocalToWorldTransform(robot).GetInverse()
meshdir=args.package/'full_chassis/meshes'; meshdir.mkdir(parents=True,exist_ok=True)

def add(p,tag,text=None,**attrs):
 e=ET.SubElement(p,tag,attrs)
 if text is not None: e.text=str(text)
 return e

def vec(v): return ' '.join(f'{float(x):.9g}' for x in v)

def matrix(prim):
 return np.array(cache.GetLocalToWorldTransform(prim) * robot_inv, dtype=float).T

def body_mesh(body):
 vertices=[]; triangles=[]; first_color=None
 inverse=cache.GetLocalToWorldTransform(body).GetInverse()
 for prim in Usd.PrimRange(body):
  if not prim.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(prim).ComputeVisibility()=='invisible': continue
  mesh=UsdGeom.Mesh(prim); points=mesh.GetPointsAttr().Get(); counts=mesh.GetFaceVertexCountsAttr().Get(); ids=mesh.GetFaceVertexIndicesAttr().Get()
  if not points or not counts or not ids: continue
  if first_color is None:
   material=UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
   if material:
    for shader in material.GetPrim().GetChildren():
     color=shader.GetAttribute('inputs:diffuseColor')
     if color and color.Get() is not None: first_color=tuple(color.Get()); break
  transform=cache.GetLocalToWorldTransform(prim)*inverse
  offset=len(vertices); vertices.extend([tuple(transform.Transform(x)) for x in points]); idx=0
  for count in counts:
   face=ids[idx:idx+count]
   for j in range(1,count-1): triangles.append([offset+face[0],offset+face[j],offset+face[j+1]])
   idx += count
 return np.asarray(vertices,dtype=float), np.asarray(triangles,dtype=int), first_color or (0.4,0.4,0.4)

def save_obj(path,v,tri):
 normals=np.cross(v[tri[:,1]]-v[tri[:,0]],v[tri[:,2]]-v[tri[:,0]])
 acc=np.zeros_like(v)
 for i in range(3): np.add.at(acc,tri[:,i],normals)
 lengths=np.linalg.norm(acc,axis=1); acc/=np.where(lengths>0,lengths,1)[:,None]
 with path.open('w') as f:
  for x in v: f.write('v %.8g %.8g %.8g\n'%tuple(x))
  for x in acc: f.write('vn %.8g %.8g %.8g\n'%tuple(x))
  for t in tri+1: f.write('f %d//%d %d//%d %d//%d\n'%(t[0],t[0],t[1],t[1],t[2],t[2]))

def hull_faces(v):
 hull=ConvexHull(v); faces=hull.simplices.copy()
 dirs=np.cross(v[faces[:,1]]-v[faces[:,0]],v[faces[:,2]]-v[faces[:,0]])
 inv=np.einsum('ij,ij->i',dirs,hull.equations[:,:3])<0
 faces[inv]=faces[inv][:,[0,2,1]]
 return faces

root=ET.Element('sdf',version='1.9'); world=add(root,'world',name='four_wheel_test')
physics=add(world,'physics',name='physics',type='ignored');add(physics,'max_step_size',0.001);add(physics,'real_time_factor',1)
for file,name in [('gz-sim-physics-system','Physics'),('gz-sim-user-commands-system','UserCommands'),('gz-sim-scene-broadcaster-system','SceneBroadcaster')]: add(world,'plugin',filename=file,name='gz::sim::systems::'+name)
light=add(world,'light',name='sun',type='directional');add(light,'pose','0 0 10 0 0 0');add(light,'diffuse','0.8 0.8 0.8 1');add(light,'direction','-0.5 0.1 -0.9')
ground=add(world,'model',name='ground');add(ground,'static','true'); gl=add(ground,'link',name='ground')
for tag in ('collision','visual'):
 element=add(gl,tag,name=tag); geom=add(element,'geometry');plane=add(geom,'plane');add(plane,'normal','0 0 1');add(plane,'size','20 20')
 if tag=='visual':
  mat=add(element,'material');add(mat,'ambient','0.45 0.45 0.45 1');add(mat,'diffuse','0.45 0.45 0.45 1');add(mat,'specular','0 0 0 1')
model=add(world,'model',name='sentry_four_wheel');add(model,'pose','0 0 0.082 0 0 0');add(model,'self_collide','false')
bodies={p.GetName():p for p in robot.GetChildren() if p.GetAttribute('physics:rigidBodyEnabled') and p.GetAttribute('physics:rigidBodyEnabled').Get()}
for name,body in bodies.items():
 link=add(model,'link',name=name); m=matrix(body);add(link,'pose',vec([*m[:3,3],*Rotation.from_matrix(m[:3,:3]).as_euler('xyz')]))
 inertial=add(link,'inertial');add(inertial,'mass',body.GetAttribute('physics:mass').Get());center=body.GetAttribute('physics:centerOfMass').Get();add(inertial,'pose',vec([*center,0,0,0]))
 inertia=add(inertial,'inertia'); diag=body.GetAttribute('physics:diagonalInertia').Get()
 for key,value in zip(['ixx','iyy','izz','ixy','ixz','iyz'],[*diag,0,0,0]):add(inertia,key,value)
 vertices,faces,color=body_mesh(body)
 if len(vertices) and len(faces):
  file=name+'.obj';save_obj(meshdir/file,vertices,faces)
  vis=add(link,'visual',name='visual');geom=add(add(vis,'geometry'),'mesh');add(geom,'uri','../full_chassis/meshes/'+file)
  mat=add(vis,'material');add(mat,'ambient',vec([*color,1]));add(mat,'diffuse',vec([*color,1]))
  if '_Roller_' in name:
   collision_name=name+'_collision.obj';save_obj(meshdir/collision_name,vertices,hull_faces(vertices))
   collision=add(link,'collision',name='roller_contact');geom=add(add(collision,'geometry'),'mesh');add(geom,'uri','../full_chassis/meshes/'+collision_name)
   friction=add(add(add(collision,'surface'),'friction'),'ode');add(friction,'mu',0.7);add(friction,'mu2',0.7)
 if name=='Chassis':
  collision=add(link,'collision',name='frame_guard');add(collision,'pose','0 0 0.04 0 0 0');box=add(add(collision,'geometry'),'box');add(box,'size','0.3 0.3 0.06')
print('Bodies exported:',len(bodies),flush=True)
joints=[p for p in stage.Traverse() if str(p.GetPath()).startswith('/World/Robot/Joints/') and p.GetTypeName() in ('PhysicsRevoluteJoint','PhysicsPrismaticJoint')]
for p in joints:
 name=p.GetName(); parent=p.GetRelationship('physics:body0').GetTargets()[0].name; child=p.GetRelationship('physics:body1').GetTargets()[0].name
 if parent not in bodies or child not in bodies: raise RuntimeError(f'Invalid joint {name}')
 kind='prismatic' if p.GetTypeName()=='PhysicsPrismaticJoint' else 'revolute'; joint=add(model,'joint',name=name,type=kind); add(joint,'parent',parent);add(joint,'child',child)
 m=matrix(bodies[parent]); local=np.asarray(p.GetAttribute('physics:localPos0').Get()); anchor=m[:3,:3]@local+m[:3,3]
 add(joint,'pose',vec([*anchor,0,0,0]),relative_to='__model__')
 q=p.GetAttribute('physics:localRot0').Get(); im=q.GetImaginary(); rot=Rotation.from_quat([*im,q.GetReal()]); basis={'X':[1,0,0],'Y':[0,1,0],'Z':[0,0,1]}[str(p.GetAttribute('physics:axis').Get())]; direction=m[:3,:3]@rot.apply(basis)
 axis=add(joint,'axis');add(axis,'xyz',vec(direction),expressed_in='__model__');limit=add(axis,'limit')
 if kind=='prismatic':
  add(limit,'lower',p.GetAttribute('physics:lowerLimit').Get());add(limit,'upper',p.GetAttribute('physics:upperLimit').Get())
  dynamics=add(axis,'dynamics');add(dynamics,'spring_reference',0);add(dynamics,'spring_stiffness',4000);add(dynamics,'damping',80)
 else: add(limit,'lower','-1e16');add(limit,'upper','1e16')
add(model,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
ET.indent(root);ET.ElementTree(root).write(args.package/'worlds/four_wheel_test.sdf',encoding='utf-8',xml_declaration=True)
world.set('name','four_wheel_drive')
add(model,'plugin',filename='libfour_wheel_drive.so',name='rm_sentry_sim::FourWheelDrive')
ET.indent(root);ET.ElementTree(root).write(args.package/'worlds/four_wheel_drive.sdf',encoding='utf-8',xml_declaration=True)
print('Joints exported:',len(joints),flush=True)
