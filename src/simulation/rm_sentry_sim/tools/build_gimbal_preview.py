#!/usr/bin/env python3
"""Attach a static CAD-only gimbal snapshot to a temporary chassis pose.

Requires the user's extracted 34_gimbal_range_expansion directory, OpenUSD,
NumPy, and the existing RMUL drive worlds. This does not simulate gimbal joints.
"""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from pxr import Usd, UsdGeom, UsdShade

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('source',type=Path)
p.add_argument('--z',type=float,default=0.34,help='Temporary source origin height in chassis frame (m)')
a=p.parse_args()
if not np.isfinite(a.z): raise ValueError('non-finite preview height')
root=Path(__file__).resolve().parents[1]
outdir=root/'gimbal_preview/meshes';outdir.mkdir(parents=True,exist_ok=True)
stage=Usd.Stage.Open(str(a.source/'gimbal_range.usda'))
if stage is None: raise RuntimeError('Cannot open gimbal USD')
gimbal=stage.GetPrimAtPath('/World/Gimbal')
if not gimbal: raise RuntimeError('Missing /World/Gimbal')
cache=UsdGeom.XformCache();gimbal_inv=cache.GetLocalToWorldTransform(gimbal).GetInverse()
groups={}; count=0
for prim in Usd.PrimRange(gimbal):
    if not prim.IsA(UsdGeom.Mesh) or '/CAD/' not in str(prim.GetPath()): continue
    if UsdGeom.Imageable(prim).ComputeVisibility()=='invisible': continue
    mesh=UsdGeom.Mesh(prim);points=mesh.GetPointsAttr().Get(); counts=mesh.GetFaceVertexCountsAttr().Get(); indices=mesh.GetFaceVertexIndicesAttr().Get()
    if points is None or counts is None or indices is None: continue
    bound=UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
    name=bound.GetPrim().GetName() if bound else 'Default'; name=''.join(c for c in name if c.isalnum() or c=='_') or 'Default'
    color=(0.45,0.45,0.45)
    if bound:
        for shader in bound.GetPrim().GetChildren():
            attr=shader.GetAttribute('inputs:diffuseColor')
            if attr and attr.Get() is not None: color=tuple(float(x) for x in attr.Get());break
    group=groups.setdefault(name, {'vertices':[], 'faces':[], 'color':color})
    transform=cache.GetLocalToWorldTransform(prim)*gimbal_inv
    offset=len(group['vertices']); group['vertices'].extend(tuple(transform.Transform(v)) for v in points)
    cursor=0
    for n in counts:
        face=indices[cursor:cursor+n]
        for i in range(1,n-1):group['faces'].append([offset+face[0],offset+face[i],offset+face[i+1]])
        cursor+=n
    count+=1
if count != 332: raise RuntimeError(f'Expected 332 source CAD meshes, found {count}')
manifest={}
for name,g in groups.items():
    v=np.asarray(g['vertices'],dtype=np.float64); tri=np.asarray(g['faces'],dtype=np.int64)
    normals=np.cross(v[tri[:,1]]-v[tri[:,0]],v[tri[:,2]]-v[tri[:,0]])
    accum=np.zeros_like(v)
    for i in range(3):np.add.at(accum,tri[:,i],normals)
    lengths=np.linalg.norm(accum,axis=1);accum/=np.where(lengths>0,lengths,1)[:,None]
    filename='gimbal_'+name.lower()+'.obj'
    with (outdir/filename).open('w') as f:
        for row in v:f.write('v %.8g %.8g %.8g\n'%tuple(row))
        for row in accum:f.write('vn %.8g %.8g %.8g\n'%tuple(row))
        for row in tri+1:f.write('f %d//%d %d//%d %d//%d\n'%(row[0],row[0],row[1],row[1],row[2],row[2]))
    manifest[name]={'file':filename,'color':g['color'],'vertices':len(v),'triangles':len(tri)}
    print(name, len(v),len(tri),flush=True)
for suffix in ('','_fast'):
    tree=ET.parse(root/f'worlds/rmul2027_drive{suffix}.sdf');world=tree.getroot().find('world');world.set('name','rmul2027_gimbal_preview'+suffix)
    chassis=world.find("model[@name='sentry_four_wheel']/link[@name='Chassis']")
    if chassis is None:raise RuntimeError('Chassis missing from world')
    for name,g in manifest.items():
        visual=ET.SubElement(chassis,'visual',name='temporary_gimbal_'+name.lower())
        ET.SubElement(visual,'pose').text=f'0 0 {a.z} 0 0 0'
        mesh=ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
        ET.SubElement(mesh,'uri').text='../gimbal_preview/meshes/'+g['file']
        material=ET.SubElement(visual,'material');color=' '.join(str(x) for x in g['color'])+' 1'
        ET.SubElement(material,'ambient').text=color;ET.SubElement(material,'diffuse').text=color
    ET.indent(tree.getroot());tree.write(root/f'worlds/rmul2027_gimbal_preview{suffix}.sdf',encoding='utf-8',xml_declaration=True)
(root/'gimbal_preview/manifest.json').write_text(json.dumps({'scope':'visual-only temporary gimbal; no physical mass, collision, joints or sensors','temporary_chassis_pose_xyz_rpy':[0,0,a.z,0,0,0],'cad_mesh_count':count,'source_geometry_usdc_sha256':hashlib.sha256((a.source/'geometry.usdc').read_bytes()).hexdigest(),'source_scene_usda_sha256':hashlib.sha256((a.source/'gimbal_range.usda').read_bytes()).hexdigest(),'groups':manifest},indent=2)+'\n')
print('Exported',count,'CAD meshes into',len(groups),'material groups')
