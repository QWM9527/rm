#!/usr/bin/env python3
"""Create a faster arena variant by approximating roller convex hulls.

The high-detail world and meshes are retained. Reported geometric error is a
one-sided maximum violation of the simplified hull's face planes.
"""
from pathlib import Path
import copy
import math
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull

root = Path(__file__).resolve().parents[1]
meshdir = root / 'full_chassis/meshes'
tree = ET.parse(root / 'worlds/rmul2027_drive.sdf')
world = tree.getroot().find('world')
world.set('name', 'rmul2027_drive_fast')
model = world.find("model[@name='sentry_four_wheel']")
# Directional support points maintain the outside envelope in many directions.
n = 64
z = 1 - 2 * (np.arange(n) + 0.5) / n
phi = np.arange(n) * (math.pi * (3 - math.sqrt(5)))
radius = np.sqrt(1 - z*z)
directions = np.stack((radius*np.cos(phi), radius*np.sin(phi), z), axis=1)
worst = 0.0
count = 0
for collision in model.findall('link/collision'):
    uri = collision.find('geometry/mesh/uri')
    if uri is None or not uri.text.endswith('_collision.obj'):
        continue
    source = meshdir / Path(uri.text).name
    vertices = []
    with source.open() as f:
        for line in f:
            if line.startswith('v '): vertices.append([float(x) for x in line.split()[1:4]])
    vertices = np.asarray(vertices)
    selected = np.unique(np.argmax(vertices @ directions.T, axis=0))
    v = vertices[selected]
    hull = ConvexHull(v)
    tri = hull.simplices.copy()
    normals = np.cross(v[tri[:, 1]]-v[tri[:, 0]], v[tri[:, 2]]-v[tri[:, 0]])
    invert = np.einsum('ij,ij->i', normals, hull.equations[:,:3]) < 0
    tri[invert] = tri[invert][:, [0,2,1]]
    normals = np.cross(v[tri[:, 1]]-v[tri[:, 0]], v[tri[:, 2]]-v[tri[:, 0]])
    acc=np.zeros_like(v)
    for i in range(3): np.add.at(acc,tri[:,i],normals)
    lengths=np.linalg.norm(acc,axis=1);acc/=np.where(lengths>0,lengths,1)[:,None]
    error = np.max(vertices @ hull.equations[:,:3].T + hull.equations[:,3])
    worst=max(worst,float(error))
    output=source.with_name(source.stem+'_fast.obj')
    with output.open('w') as f:
        for row in v: f.write('v %.9g %.9g %.9g\n' % tuple(row))
        for row in acc: f.write('vn %.9g %.9g %.9g\n' % tuple(row))
        for row in tri+1: f.write('f %d//%d %d//%d %d//%d\n' % (row[0],row[0],row[1],row[1],row[2],row[2]))
    uri.text = '../full_chassis/meshes/'+output.name
    count += 1
ET.indent(tree.getroot()); tree.write(root/'worlds/rmul2027_drive_fast.sdf',encoding='utf-8',xml_declaration=True)
print(f'{count} roller hulls simplified; maximum plane error {worst*1000:.3f} mm; max vertices per roller {n}')
