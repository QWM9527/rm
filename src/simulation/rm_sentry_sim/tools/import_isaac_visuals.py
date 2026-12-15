#!/usr/bin/env python3
"""Export a static Gazebo preview from the supplied Isaac scene (requires usd-core, numpy)."""
import argparse
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, UsdShade

p = argparse.ArgumentParser()
p.add_argument('source', type=Path, help='Extracted 05_arena_teleop directory')
p.add_argument('destination', type=Path, help='Output mesh directory')
a = p.parse_args()
a.destination.mkdir(parents=True, exist_ok=True)
triangles = np.load(a.source / 'rmul2027/arena_triangles.npy')
colors = np.round(np.fromfile(a.source / 'rmul2027/sw_meshes/body_0000_colors.f32', dtype='<f4').reshape(-1, 3), 6)
if len(colors) != len(triangles):
    raise ValueError('Arena face colors do not match triangles')
palette, color_indices = np.unique(colors, axis=0, return_inverse=True)
with (a.destination / 'rmul2027_arena.mtl').open('w') as f:
    for i, c in enumerate(palette):
        f.write('newmtl arena_%d\nKa %.6f %.6f %.6f\nKd %.6f %.6f %.6f\nKs 0 0 0\n\n' % (i, *c, *c))
with (a.destination / 'rmul2027_arena.obj').open('w') as f:
    f.write('# Original CAD triangles, meters, Z up\nmtllib rmul2027_arena.mtl\n')
    for v in triangles.reshape(-1, 3):
        f.write('v %.8g %.8g %.8g\n' % tuple(v))
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    if np.any(lengths == 0):
        raise ValueError('Arena contains degenerate triangles')
    normals /= lengths[:, None]
    for normal in normals:
        f.write('vn %.8g %.8g %.8g\n' % tuple(normal))
    for i in range(len(triangles)):
        f.write('usemtl arena_%d\nf %d//%d %d//%d %d//%d\n' % (color_indices[i], 3*i+1, i+1, 3*i+2, i+1, 3*i+3, i+1))

stage = Usd.Stage.Open(str(a.source / 'arena_chassis.usda'))
if stage is None:
    raise RuntimeError('Cannot open Isaac USD scene')
robot = stage.GetPrimAtPath('/World/Robot')
cache = UsdGeom.XformCache()
world_to_robot = cache.GetLocalToWorldTransform(robot).GetInverse()
# Gazebo may ignore OBJ/MTL material assignments. Export separate meshes so
# each SDF visual can specify an explicit material.
materials = ['Chassis', 'Carrier', 'Hub', 'Rubber', 'Fixed', 'Spring', 'fallback']
files = {name: (a.destination / ('sentry_' + name.lower() + '.obj')).open('w') for name in materials}
offsets = {name: 1 for name in materials}
robot_colors = {'Chassis': (0.38, 0.43, 0.48), 'Carrier': (0.13, 0.36, 0.60), 'Hub': (0.22, 0.25, 0.29), 'Rubber': (0.06, 0.065, 0.07), 'Fixed': (0.18, 0.42, 0.29), 'Spring': (0.65, 0.42, 0.14), 'fallback': (0.5, 0.5, 0.5)}
with (a.destination / 'sentry_colors.mtl').open('w') as mtl:
    for name, color in robot_colors.items():
        mtl.write('newmtl %s\nKa %.6f %.6f %.6f\nKd %.6f %.6f %.6f\nKs 0 0 0\n\n' % (name, *color, *color))
for name, f in files.items():
    f.write('mtllib sentry_colors.mtl\nusemtl %s\n' % name)
count = 0
try:
    for prim in Usd.PrimRange(robot):
        if not prim.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(prim).ComputeVisibility() == 'invisible':
            continue
        mesh = UsdGeom.Mesh(prim)
        points, faces, indices = mesh.GetPointsAttr().Get(), mesh.GetFaceVertexCountsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get()
        if points is None or faces is None or indices is None:
            continue
        bound = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
        name = bound.GetPrim().GetName() if bound else 'fallback'
        if name not in files:
            name = 'fallback'
        f = files[name]
        offset = offsets[name]
        transform = cache.GetLocalToWorldTransform(prim) * world_to_robot
        vertices = np.asarray([transform.Transform(point) for point in points], dtype=np.float64)
        for v in vertices:
            f.write('v %.8g %.8g %.8g\n' % tuple(v))
        normals = np.zeros_like(vertices)
        cursor = 0
        for n in faces:
            face = indices[cursor:cursor+n]
            if n >= 3:
                for j in range(1, n-1):
                    i0, i1, i2 = face[0], face[j], face[j+1]
                    normal = np.cross(vertices[i1] - vertices[i0], vertices[i2] - vertices[i0])
                    normals[i0] += normal
                    normals[i1] += normal
                    normals[i2] += normal
            cursor += n
        lengths = np.linalg.norm(normals, axis=1)
        lengths[lengths == 0] = 1
        normals /= lengths[:, None]
        for normal in normals:
            f.write('vn %.8g %.8g %.8g\n' % tuple(normal))
        cursor = 0
        for n in faces:
            face = indices[cursor:cursor+n]
            if n >= 3:
                for j in range(1, n-1):
                    f.write('f %d//%d %d//%d %d//%d\n' % (offset+face[0], offset+face[0], offset+face[j], offset+face[j], offset+face[j+1], offset+face[j+1]))
            cursor += n
        offsets[name] += len(points)
        count += 1
finally:
    for f in files.values():
        f.close()
print(f'Exported {len(triangles)} arena triangles and {count} robot visual meshes')
