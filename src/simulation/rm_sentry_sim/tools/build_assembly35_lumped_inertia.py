#!/usr/bin/env python3
"""Compute stage-35 neutral-pose equivalent inertia in the chassis frame.

The nine moving gimbal bodies and fixed chassis are rigidly lumped. This is an
approximation for testing vehicle load, not a moving-gimbal dynamics model.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom

p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);a=p.parse_args()
src=a.source.resolve();stage=Usd.Stage.Open(str(src/'vehicle_assembly.usda'))
if not stage: raise RuntimeError('Cannot open stage-35 assembly')
readback=json.loads((src/'mass_readback_after_merge.json').read_text())
cache=UsdGeom.XformCache();chassis=stage.GetPrimAtPath('/World/Robot/Chassis')
if not chassis: raise RuntimeError('Missing chassis')
inv=cache.GetLocalToWorldTransform(chassis).GetInverse(); entries=[]
for index,path in enumerate(readback['paths']):
    prim=stage.GetPrimAtPath(path)
    if not prim or not prim.IsActive(): raise RuntimeError(f'Missing active body {path}')
    h=np.asarray(cache.GetLocalToWorldTransform(prim)*inv,dtype=float).T
    mass=float(readback['mass_kg'][index][0]); com=np.asarray(readback['com_local_m'][index],dtype=float)
    local=np.asarray(readback['inertia_local_about_com_kgm2'][index],dtype=float)
    if not (np.isfinite(h).all() and np.isfinite(com).all() and np.isfinite(local).all() and mass>0):raise ValueError(f'Invalid data: {path}')
    if np.max(np.abs(local-local.T))>1e-5:raise ValueError(f'Asymmetric inertia: {path}')
    local=(local+local.T)*.5
    position=h[:3,:3]@com+h[:3,3]; rotated=h[:3,:3]@local@h[:3,:3].T
    entries.append((path,mass,position,rotated))
total=sum(m for _,m,_,_ in entries); center=sum(m*p for _,m,p,_ in entries)/total
inertia=np.zeros((3,3))
for _,mass,position,rotated in entries:
    d=position-center;inertia+=rotated+mass*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
inertia=(inertia+inertia.T)*.5;eigen=np.linalg.eigvalsh(inertia)
if min(eigen)<=0 or eigen[-1]>sum(eigen[:2])+1e-9:raise ValueError('Nonphysical combined inertia')
if abs(total-24.)>1e-4:raise ValueError(f'Unexpected stage-35 chassis + gimbal mass {total}')
out=Path(__file__).resolve().parents[1]/'assembly35/lumped_inertia.json'
report={'scope':'neutral-pose rigidly lumped chassis and gimbal; provisional source masses; not moving-gimbal dynamics',
        'source_scene_sha256':hashlib.sha256((src/'vehicle_assembly.usda').read_bytes()).hexdigest(),
        'source_mass_readback_sha256':hashlib.sha256((src/'mass_readback_after_merge.json').read_bytes()).hexdigest(),
        'bodies':[{'path':path,'mass_kg':mass,'com_chassis_m':pos.tolist()} for path,mass,pos,_ in entries],
        'mass_kg':total,'com_chassis_m':center.tolist(),'inertia_about_com_chassis_kg_m2':inertia.tolist(),
        'principal_moments_kg_m2':eigen.tolist(),'other_wheel_bodies_mass_kg':4.0,'total_vehicle_mass_kg':total+4.0}
out.write_text(json.dumps(report,indent=2)+'\n')
print('chassis+gimbal mass',total,'kg; COM',center,'m; inertia eigenvalues',eigen)
