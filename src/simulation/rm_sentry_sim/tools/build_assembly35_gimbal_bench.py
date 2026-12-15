#!/usr/bin/env python3
"""Build isolated stage-35 skeleton benches; neither is a vehicle model.

Requires OpenUSD, NumPy and SciPy. The tree variant removes loop joints and
adds ideal linear mimics; gas-slider closure is intentionally absent.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd, UsdGeom, UsdPhysics

p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);a=p.parse_args()
src=a.source.resolve();stage=Usd.Stage.Open(str(src/'vehicle_assembly.usda'))
if not stage:raise RuntimeError('Could not open stage')
cache=UsdGeom.XformCache();chassis=stage.GetPrimAtPath('/World/Robot/Chassis');inv=cache.GetLocalToWorldTransform(chassis).GetInverse()
readback=json.loads((src/'mass_readback_after_merge.json').read_text())
bodies={path.rsplit('/',1)[-1]:(stage.GetPrimAtPath(path),i) for i,path in enumerate(readback['paths'])}
if len(bodies)!=10:raise ValueError('Unexpected body count')
def mat(prim):return np.asarray(cache.GetLocalToWorldTransform(prim)*inv,dtype=float).T
def add(parent,tag,text=None,**kw):
 e=ET.SubElement(parent,tag,kw)
 if text is not None:e.text=str(text)
 return e
def vec(x):return ' '.join(f'{v:.12g}' for v in x)
report=[]
for variant in ('closed','tree','slider_tree'):
 root=ET.Element('sdf',version='1.11');world=add(root,'world',name='stage35_gimbal_'+variant)
 physics=add(world,'physics',name='physics',type='ignored');add(physics,'max_step_size','0.001')
 for f,name in [('gz-sim-physics-system','Physics'),('gz-sim-user-commands-system','UserCommands'),('gz-sim-scene-broadcaster-system','SceneBroadcaster')]:add(world,'plugin',filename=f,name='gz::sim::systems::'+name)
 model=add(world,'model',name='stage35_gimbal');add(model,'self_collide','false')
 for name,(prim,i) in bodies.items():
  h=mat(prim);link=add(model,'link',name=name);add(link,'pose',vec([*h[:3,3],*Rotation.from_matrix(h[:3,:3]).as_euler('xyz')]))
  inert=add(link,'inertial');add(inert,'mass',readback['mass_kg'][i][0]);add(inert,'pose',vec([*readback['com_local_m'][i],0,0,0]));tensor=add(inert,'inertia');I=np.asarray(readback['inertia_local_about_com_kgm2'][i]);I=(I+I.T)*.5
  for k,v in [('ixx',I[0,0]),('iyy',I[1,1]),('izz',I[2,2]),('ixy',I[0,1]),('ixz',I[0,2]),('iyz',I[1,2])]:add(tensor,k,f'{v:.12g}')
  visual=add(link,'visual',name='origin');add(add(add(visual,'geometry'),'sphere'),'radius','0.008')
 fixed=add(model,'joint',name='world_to_chassis',type='fixed');add(fixed,'parent','world');add(fixed,'child','Chassis')
 prims=[x for x in Usd.PrimRange(stage.GetPrimAtPath('/World/Gimbal/Joints')) if x.IsA(UsdPhysics.Joint)]
 if len(prims)!=12:raise ValueError(f'Expected 12 joints, got {len(prims)}')
 skip=({'ArmBase','ArmUWB','GasSlide'} if variant=='tree' else {'ArmBase','ArmUWB','GasArm'} if variant=='slider_tree' else set())
 mimic={'CrankCoupler':('FoldDrive',-1),'CouplerArm':('FoldDrive',1),'CrankUWB':('FoldDrive',-1),'Yaw2Output':('GM6020Input',1)}
 for prim in prims:
  name=prim.GetName();path0=prim.GetRelationship('physics:body0').GetTargets()[0];path1=prim.GetRelationship('physics:body1').GetTargets()[0]
  parents=[str(path0).rsplit('/',1)[-1],str(path1).rsplit('/',1)[-1]];anchors=[]
  for i,path in enumerate((path0,path1)):
   h=mat(stage.GetPrimAtPath(path));local=np.asarray(prim.GetAttribute(f'physics:localPos{i}').Get(),dtype=float);anchors.append(h[:3,:3]@local+h[:3,3])
  error=float(np.linalg.norm(anchors[0]-anchors[1]))
  if error>1e-5:raise ValueError(f'{name} anchor mismatch {error}')
  if variant=='closed':
   q_local=prim.GetAttribute('physics:localRot0').Get()
   basis_local={'X':[1,0,0],'Y':[0,1,0],'Z':[0,0,1]}[str(prim.GetAttribute('physics:axis').Get())]
   axis_local=Rotation.from_quat([*q_local.GetImaginary(),q_local.GetReal()]).apply(basis_local)
   q_child=prim.GetAttribute('physics:localRot1').Get()
   axis_child=Rotation.from_quat([*q_child.GetImaginary(),q_child.GetReal()]).apply(basis_local)
   report.append({'name':name,'parent':parents[0],'child':parents[1],'parent_anchor_local_m':list(map(float,prim.GetAttribute('physics:localPos0').Get())),'child_anchor_local_m':list(map(float,prim.GetAttribute('physics:localPos1').Get())),'parent_axis_local':axis_local.tolist(),'child_axis_local':axis_child.tolist(),'anchor_error_m':error})
  if name in skip:continue
  kind='prismatic' if prim.GetTypeName()=='PhysicsPrismaticJoint' else 'revolute'
  joint=add(model,'joint',name=name,type=kind);add(joint,'parent',parents[0]);add(joint,'child',parents[1]);add(joint,'pose',vec([*anchors[0],0,0,0]),relative_to='__model__')
  q=prim.GetAttribute('physics:localRot0').Get();basis={'X':[1,0,0],'Y':[0,1,0],'Z':[0,0,1]}[str(prim.GetAttribute('physics:axis').Get())]
  axis=mat(stage.GetPrimAtPath(path0))[:3,:3]@Rotation.from_quat([*q.GetImaginary(),q.GetReal()]).apply(basis)
  ax=add(joint,'axis');add(ax,'xyz',vec(axis),expressed_in='__model__');lim=add(ax,'limit')
  lo=prim.GetAttribute('physics:lowerLimit').Get();hi=prim.GetAttribute('physics:upperLimit').Get()
  lo=float(lo) if lo is not None and math.isfinite(float(lo)) else -1e16;hi=float(hi) if hi is not None and math.isfinite(float(hi)) else 1e16
  if kind=='revolute':lo=math.radians(lo) if abs(lo)<1e15 else lo;hi=math.radians(hi) if abs(hi)<1e15 else hi
  add(lim,'lower',lo);add(lim,'upper',hi)
  if variant in ('tree','slider_tree') and name in mimic:
   leader,ratio=mimic[name];m=add(ax,'mimic',joint=leader,axis='axis');add(m,'multiplier',ratio);add(m,'offset',0);add(m,'reference',0)
 add(model,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
 dest=Path(__file__).resolve().parents[1]/'assembly35';dest.mkdir(exist_ok=True);ET.indent(root);ET.ElementTree(root).write(dest/f'gimbal_{variant}_bench.sdf',encoding='utf-8',xml_declaration=True)
(dest/'gimbal_bench_report.json').write_text(json.dumps({'scope':'isolated skeleton, no CAD collisions, no actuator controller','source':'stage35 vehicle_assembly.usda','joints':report,'tree_removed':['ArmBase','ArmUWB','GasSlide'],'tree_limitation':'linear mimic, no gas slider closure or calibrated belt dynamics'},indent=2)+'\n')
print('Generated stage35 closed and tree benches; max anchor mismatch m',max(x['anchor_error_m'] for x in report))

# Reproducible controller smoke benches. Force limit is deliberately higher
# than the source's tentative 0.5 Nm and is NOT a motor specification.
for suffix,gravity in [('zero_g','0 0 0'),('gravity','0 0 -9.81')]:
    tree=ET.parse(dest/'gimbal_tree_bench.sdf');world=tree.getroot().find('world')
    add(world,'gravity',gravity)
    model=world.find("model[@name='stage35_gimbal']")
    ctl=add(model,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
    for key,value in [('joint_name','FoldDrive'),('topic','/test/fold'),('p_gain','5'),('i_gain','0'),('d_gain','0.5'),('cmd_max','3'),('cmd_min','-3')]:add(ctl,key,value)
    ET.indent(tree.getroot());tree.write(dest/f'gimbal_tree_{suffix}_drive_bench.sdf',encoding='utf-8',xml_declaration=True)
# Soft slider is a numerical experiment; it exerts artificial correcting
# wrenches and does not model the source gas spring or its force.
tree=ET.parse(dest/'gimbal_tree_gravity_drive_bench.sdf');world=tree.getroot().find('world');model=world.find("model[@name='stage35_gimbal']")
ctl=model.find("plugin[@name='gz::sim::systems::JointPositionController']")
for key,value in [('p_gain','80'),('d_gain','3'),('cmd_max','30'),('cmd_min','-30')]:ctl.find(key).text=value
slider=next(j for j in report if j['name']=='GasSlide')
plugin=add(model,'plugin',filename='libgimbal_soft_slider.so',name='rm_sentry_sim::GimbalSoftSlider')
for key,value in [('parent',slider['parent']),('child',slider['child']),('parent_anchor',vec(slider['parent_anchor_local_m'])),('child_anchor',vec(slider['child_anchor_local_m'])),('parent_axis',vec(slider['parent_axis_local'])),('child_axis',vec(slider['child_axis_local'])),('linear_stiffness','1200'),('linear_damping','25'),('angular_stiffness','3'),('angular_damping','0.15'),('max_force','100'),('max_torque','3')]:add(plugin,key,value)
ET.indent(tree.getroot());tree.write(dest/'gimbal_tree_soft_slider_bench.sdf',encoding='utf-8',xml_declaration=True)

# Alternative tree keeps the true gas-slider joint; the arm-end hinge is open.
tree=ET.parse(dest/'gimbal_slider_tree_bench.sdf');world=tree.getroot().find('world');add(world,'gravity','0 0 -9.81');model=world.find("model[@name='stage35_gimbal']")
ctl=add(model,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
for key,value in [('joint_name','FoldDrive'),('topic','/test/fold'),('p_gain','80'),('i_gain','0'),('d_gain','3'),('cmd_max','30'),('cmd_min','-30')]:add(ctl,key,value)
ET.indent(tree.getroot());tree.write(dest/'gimbal_slider_tree_drive_bench.sdf',encoding='utf-8',xml_declaration=True)
# Alternate tree retains the slider and closes its far-end hinge using bounded
# soft wrenches. This is a numerical surrogate, not a physical pin joint.
tree=ET.parse(dest/'gimbal_slider_tree_drive_bench.sdf');model=tree.getroot().find(".//model[@name='stage35_gimbal']")
anchor=next(j for j in report if j['name']=='GasArm')
plugin=add(model,'plugin',filename='libgimbal_soft_slider.so',name='rm_sentry_sim::GimbalSoftSlider')
for key,value in [('mode','anchor'),('parent',anchor['parent']),('child',anchor['child']),('parent_anchor',vec(anchor['parent_anchor_local_m'])),('child_anchor',vec(anchor['child_anchor_local_m'])),('parent_axis',vec(anchor['parent_axis_local'])),('child_axis',vec(anchor['child_axis_local'])),('linear_stiffness','1800'),('linear_damping','50'),('angular_stiffness','5'),('angular_damping','0.25'),('max_force','200'),('max_torque','5')]:add(plugin,key,value)
ET.indent(tree.getroot());tree.write(dest/'gimbal_slider_tree_soft_anchor_bench.sdf',encoding='utf-8',xml_declaration=True)
# Further diagnostic only: higher stiffness and integral control for a
# standalone gravity-loaded bench. These values are not motor specifications.
tree=ET.parse(dest/'gimbal_slider_tree_soft_anchor_bench.sdf');model=tree.getroot().find(".//model[@name='stage35_gimbal']")
soft=model.find("plugin[@name='rm_sentry_sim::GimbalSoftSlider']")
for key,value in [('linear_stiffness','50000'),('linear_damping','450'),('max_force','400')]:soft.find(key).text=value
ctl=model.find("plugin[@name='gz::sim::systems::JointPositionController']");ctl.find('i_gain').text='30';add(ctl,'i_max','15');add(ctl,'i_min','-15')
ET.indent(tree.getroot());tree.write(dest/'gimbal_slider_tree_diagnostic_bench.sdf',encoding='utf-8',xml_declaration=True)
# Bench all three axes, still isolated from the vehicle.
tree=ET.parse(dest/'gimbal_slider_tree_diagnostic_bench.sdf');model=tree.getroot().find(".//model[@name='stage35_gimbal']")
for joint,topic,p,i,d,cap in [('GM6020Input','/test/yaw','5','2','0.15','2'),('HeadPitch','/test/head','30','10','1.2','10')]:
    ctl=add(model,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
    for key,value in [('joint_name',joint),('topic',topic),('p_gain',p),('i_gain',i),('d_gain',d),('cmd_max',cap),('cmd_min','-'+cap),('i_max',cap),('i_min','-'+cap)]:add(ctl,key,value)
ET.indent(tree.getroot());tree.write(dest/'gimbal_slider_tree_three_axis_bench.sdf',encoding='utf-8',xml_declaration=True)
