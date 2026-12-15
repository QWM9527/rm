#!/usr/bin/env python3
"""Export stage-35 visible chassis and fixed gimbal mount in chassis coordinates.

Usage: PYTHONPATH=<usd-core> python3 export_assembly35.py <extracted-35_vehicle_assembly>
The source composition and its visibility are honored. Output is visual only.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, UsdShade

p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);a=p.parse_args()
source=a.source.resolve();package=Path(__file__).resolve().parents[1]
out=package/'assembly35';meshdir=out/'meshes';meshdir.mkdir(parents=True,exist_ok=True)
stage=Usd.Stage.Open(str(source/'vehicle_assembly.usda'))
if not stage:raise RuntimeError('Cannot open stage 35')
chassis=stage.GetPrimAtPath('/World/Robot/Chassis');gimbal=stage.GetPrimAtPath('/World/Gimbal')
if not chassis or not gimbal:raise RuntimeError('Missing robot chassis or gimbal')
cache=UsdGeom.XformCache();chassis_inv=cache.GetLocalToWorldTransform(chassis).GetInverse()
mount=np.array(cache.GetLocalToWorldTransform(gimbal)*chassis_inv,dtype=float).T
bodies={};visible=hidden=0
for prim in Usd.PrimRange(chassis):
    if not prim.IsA(UsdGeom.Mesh):continue
    if UsdGeom.Imageable(prim).ComputeVisibility()=='invisible':hidden+=1;continue
    mesh=UsdGeom.Mesh(prim);points=mesh.GetPointsAttr().Get();counts=mesh.GetFaceVertexCountsAttr().Get();indices=mesh.GetFaceVertexIndicesAttr().Get()
    if points is None or counts is None or indices is None:continue
    mat=UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
    name=(mat.GetPrim().GetName() if mat else 'Default');key=''.join(x for x in name if x.isalnum() or x=='_')
    color=(.45,.45,.45)
    if mat:
        for q in Usd.PrimRange(mat.GetPrim()):
            attr=q.GetAttribute('inputs:diffuseColor')
            if attr and attr.Get() is not None:color=tuple(map(float,attr.Get()));break
    item=bodies.setdefault(key,{'vertices':[],'faces':[],'color':color,'count':0,'offset':0})
    if not np.allclose(item['color'],color):raise RuntimeError(f'Material name collision: {key}')
    matrix=np.asarray(cache.GetLocalToWorldTransform(prim)*chassis_inv,dtype=float).T
    xyz=np.asarray(points,dtype=float);xyz=xyz@matrix[:3,:3].T+matrix[:3,3]
    counts=np.asarray(counts,dtype=int);indices=np.asarray(indices,dtype=int)
    if len(counts) and np.all(counts==3):tri=indices.reshape(-1,3)
    else:
        tri=[];start=0
        for count in counts:
            face=indices[start:start+count];tri.extend((face[0],face[k],face[k+1]) for k in range(1,count-1));start+=count
        tri=np.asarray(tri,dtype=int).reshape(-1,3)
    item['vertices'].append(xyz);item['faces'].append(tri+item['offset']);item['offset']+=len(xyz);item['count']+=1;visible+=1
manifest=[]
for name,item in bodies.items():
    v=np.concatenate(item['vertices']);faces=np.concatenate(item['faces']);normals=np.cross(v[faces[:,1]]-v[faces[:,0]],v[faces[:,2]]-v[faces[:,0]])
    acc=np.zeros_like(v)
    for i in range(3):np.add.at(acc,faces[:,i],normals)
    lengths=np.linalg.norm(acc,axis=1);acc/=np.where(lengths>0,lengths,1)[:,None]
    filename=f'chassis_{name.lower()}.obj'
    with (meshdir/filename).open('w') as f:
        np.savetxt(f,v,fmt='v %.8g %.8g %.8g');np.savetxt(f,acc,fmt='vn %.8g %.8g %.8g')
        ids=faces+1;np.savetxt(f,np.repeat(ids,2,axis=1),fmt='f %d//%d %d//%d %d//%d')
    manifest.append({'material':name,'file':filename,'color':item['color'],'source_meshes':item['count'],'vertices':len(v),'triangles':len(faces)})
    print(name,item['count'],len(v),flush=True)
if hidden<1 or visible<900:raise RuntimeError(f'Unexpected stage composition: {visible} visible, {hidden} hidden meshes')
(out/'manifest.json').write_text(json.dumps({'source':'35_vehicle_assembly/vehicle_assembly.usda',
    'scene_sha256':hashlib.sha256((source/'vehicle_assembly.usda').read_bytes()).hexdigest(),
    'gimbal_to_chassis_matrix':mount.tolist(),'visible_chassis_meshes':visible,'hidden_chassis_meshes':hidden,
    'scope':'visual-only stage 35 chassis and fixed mount; mass and collision are unchanged',
    'groups':manifest},indent=2)+'\n')
print('Exported',visible,'visible chassis meshes; skipped',hidden,'hidden; groups',len(manifest))
