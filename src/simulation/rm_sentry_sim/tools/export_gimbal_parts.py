#!/usr/bin/env python3
"""Export original 332 CAD meshes by rigid body and material for pose preview."""
import argparse
import json
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, UsdShade

p=argparse.ArgumentParser();p.add_argument('source',type=Path);a=p.parse_args()
package=Path(__file__).resolve().parents[1];outdir=package/'gimbal_preview/parts';outdir.mkdir(parents=True,exist_ok=True)
stage=Usd.Stage.Open(str(a.source/'gimbal_range.usda'));root=stage.GetPrimAtPath('/World/Gimbal');cache=UsdGeom.XformCache();inv=cache.GetLocalToWorldTransform(root).GetInverse()
meta=json.loads((package/'gimbal_preview/gimbal_kinematics.json').read_text());count=0;groups=[]
for body,path in meta['bodies'].items():
    prim=stage.GetPrimAtPath(path);materials={}
    for meshprim in Usd.PrimRange(prim):
        if not meshprim.IsA(UsdGeom.Mesh) or '/CAD/' not in str(meshprim.GetPath()) or UsdGeom.Imageable(meshprim).ComputeVisibility()=='invisible':continue
        mesh=UsdGeom.Mesh(meshprim);pts=mesh.GetPointsAttr().Get();faces=mesh.GetFaceVertexCountsAttr().Get();idx=mesh.GetFaceVertexIndicesAttr().Get()
        if pts is None or faces is None or idx is None:continue
        bound=UsdShade.MaterialBindingAPI(meshprim).ComputeBoundMaterial()[0];name=bound.GetPrim().GetName() if bound else 'Default'
        name=''.join(c for c in name if c.isalnum() or c=='_') or 'Default';color=(.45,.45,.45)
        if bound:
            for shader in bound.GetPrim().GetChildren():
                a=shader.GetAttribute('inputs:diffuseColor')
                if a and a.Get() is not None:color=tuple(map(float,a.Get()));break
        g=materials.setdefault(name,{'vertices':[],'faces':[],'color':color});offset=len(g['vertices']);tf=cache.GetLocalToWorldTransform(meshprim)*inv
        g['vertices'].extend(tuple(tf.Transform(p)) for p in pts);cursor=0
        for n in faces:
            face=idx[cursor:cursor+n]
            for i in range(1,n-1):g['faces'].append([offset+face[0],offset+face[i],offset+face[i+1]])
            cursor+=n
        count+=1
    for material,g in materials.items():
        v=np.asarray(g['vertices'],dtype=float);f=np.asarray(g['faces'],dtype=np.int64)
        normals=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]);acc=np.zeros_like(v)
        for i in range(3):np.add.at(acc,f[:,i],normals)
        lengths=np.linalg.norm(acc,axis=1);acc/=np.where(lengths>0,lengths,1)[:,None]
        filename=f'{body}_{material.lower()}.obj'
        with (outdir/filename).open('w') as o:
            for x in v:o.write('v %.8g %.8g %.8g\n'%tuple(x))
            for x in acc:o.write('vn %.8g %.8g %.8g\n'%tuple(x))
            for x in f+1:o.write('f %d//%d %d//%d %d//%d\n'%(x[0],x[0],x[1],x[1],x[2],x[2]))
        groups.append({'body':body,'material':material,'file':filename,'color':g['color']})
    print(body,'materials',len(materials),'running CAD meshes',count,flush=True)
if count!=332:raise RuntimeError(f'Expected 332 CAD meshes, got {count}')
(package/'gimbal_preview/parts_manifest.json').write_text(json.dumps({'scope':'kinematic visualization only','mesh_count':count,'groups':groups},indent=2)+'\n')
print('Exported',count,'CAD meshes into',len(groups),'body-material groups')
