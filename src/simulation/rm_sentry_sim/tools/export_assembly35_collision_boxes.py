#!/usr/bin/env python3
"""Approximate each enabled stage-35 collision mesh by a local oriented box.

Boxes are conservative approximations, not exact collision meshes. The output
contains no contact materials and is for experimental Gazebo obstacle contact.
"""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom,UsdPhysics

p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);a=p.parse_args();src=a.source.resolve()
s=Usd.Stage.Open(str(src/'vehicle_assembly.usda'))
if not s:raise RuntimeError('Cannot open stage-35 USD')
cache=UsdGeom.XformCache();names=['Chassis','Crank','Coupler','Arm','UWB','Head','GasRod','GasBarrel','YawCarrier','MotorRotor'];shapes=[];disabled=0;fallback=0
for name in names:
 path='/World/Robot/Chassis' if name=='Chassis' else '/World/Gimbal/'+name
 body=s.GetPrimAtPath(path)
 if not body:raise RuntimeError(f'Missing {path}')
 inv=cache.GetLocalToWorldTransform(body).GetInverse()
 for prim in Usd.PrimRange(body):
  if not prim.HasAPI(UsdPhysics.CollisionAPI):continue
  enabled=prim.GetAttribute('physics:collisionEnabled').Get()
  if enabled is False:disabled+=1;continue
  if prim.IsA(UsdGeom.Mesh):
   points=UsdGeom.Mesh(prim).GetPointsAttr().Get()
   if points is None or len(points)<3:raise ValueError(f'Missing mesh points {prim.GetPath()}')
   v=np.asarray(points,dtype=float);lo=v.min(axis=0);hi=v.max(axis=0)
  elif prim.IsA(UsdGeom.Cube):
   size=UsdGeom.Cube(prim).GetSizeAttr().Get();size=2.0 if size is None else float(size);lo=np.full(3,-size/2);hi=np.full(3,size/2)
  else:raise ValueError(f'Unsupported collider {prim.GetPath()} type {prim.GetTypeName()}')
  transform=np.asarray(cache.GetLocalToWorldTransform(prim)*inv,dtype=float).T
  linear=transform[:3,:3];center=linear@((lo+hi)/2)+transform[:3,3];lengths=np.linalg.norm(linear,axis=0)
  if not np.isfinite(transform).all() or np.min(lengths)<1e-10:raise ValueError(f'Invalid transform {prim.GetPath()}')
  axes=linear/lengths;size=(hi-lo)*lengths
  if not np.allclose(axes.T@axes,np.eye(3),atol=1e-6):
   # Shear cannot be represented by an SDF oriented box: conservatively use
   # a bounding box in the body frame instead.
   corners=np.array(list(itertools.product(*zip(lo,hi))));body_corners=corners@linear.T+transform[:3,3]
   low=body_corners.min(axis=0);high=body_corners.max(axis=0);center=(low+high)/2;size=high-low;axes=np.eye(3);fallback+=1
  elif np.linalg.det(axes)<0:axes[:,0]*=-1
  size=np.maximum(size,0.0002)
  if not np.isfinite(size).all() or np.max(size)>5:raise ValueError(f'Invalid box size {prim.GetPath()}: {size}')
  rpy=Rotation.from_matrix(axes).as_euler('xyz')
  shapes.append({'body':name,'source':str(prim.GetPath()),'xyz':center.tolist(),'rpy':rpy.tolist(),'size':size.tolist()})
expected={'Chassis':19,'Crank':3,'Coupler':1,'Arm':18,'UWB':10,'Head':90,'GasRod':2,'GasBarrel':2,'YawCarrier':19,'MotorRotor':3}
counts={name:sum(x['body']==name for x in shapes) for name in names}
if counts!=expected:raise RuntimeError(f'Unexpected enabled collider counts {counts}')
out=Path(__file__).resolve().parents[1]/'assembly35/collision_boxes.json'
out.write_text(json.dumps({'scope':'oriented bounding boxes around source collision geometry; approximate, not calibrated','source_scene_sha256':hashlib.sha256((src/'vehicle_assembly.usda').read_bytes()).hexdigest(),'source_enabled_count':len(shapes),'source_disabled_count':disabled,'shear_fallback_count':fallback,'counts':counts,'shapes':shapes},indent=2)+'\n')
print('collision boxes',counts,'disabled skipped',disabled,'shear fallback',fallback)
