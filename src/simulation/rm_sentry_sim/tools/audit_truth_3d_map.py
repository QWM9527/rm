#!/usr/bin/env python3
"""Audit a ground-truth-assisted simulation PCD against its arena mesh.

Sample-to-mesh distances are approximate, and cells without hits are unknown,
not necessarily inaccessible. This does not measure real localization quality.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def read_map(path):
    header, data = path.read_bytes().split(b'DATA binary\n', 1)
    if b'frame: sim_odom' not in header or b'FIELDS x y z\n' not in header or len(data) % 12:
        raise ValueError('Expected a binary XYZ sim_odom ground-truth-assisted PCD')
    pts = np.frombuffer(data, dtype='<f4').reshape(-1, 3).astype(np.float64)
    if len(pts) == 0 or not np.isfinite(pts).all():
        raise ValueError('Point cloud is empty or contains non-finite values')
    return pts


def read_mesh(path):
    vertices, triangles = [], []
    with path.open() as stream:
        for line in stream:
            if line.startswith('v '):
                vertices.append([float(v) for v in line.split()[1:4]])
            elif line.startswith('f '):
                indices = [int(v.split('/')[0]) - 1 for v in line.split()[1:]]
                if any(v < 0 for v in indices):
                    raise ValueError('Negative OBJ indices are not supported')
                triangles.extend((indices[0], indices[k], indices[k+1]) for k in range(1, len(indices)-1))
    v = np.asarray(vertices, dtype=np.float64)
    if v.ndim != 2 or v.shape[1] != 3 or not triangles or not np.isfinite(v).all():
        raise ValueError('Invalid arena mesh')
    return v, v[np.asarray(triangles, dtype=np.int64)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('--mesh', type=Path, default=Path(__file__).resolve().parents[1]/'meshes/rmul2027_arena.obj')
    parser.add_argument('--samples', type=int, default=300000)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.samples < 10000:
        parser.error('--samples must be at least 10000')
    points = read_map(args.pcd)
    vertices, faces = read_mesh(args.mesh)
    area = np.linalg.norm(np.cross(faces[:,1]-faces[:,0], faces[:,2]-faces[:,0]), axis=1) * .5
    if area.sum() <= 0:
        raise ValueError('Mesh has no surface area')
    rng = np.random.default_rng(13)
    ids = rng.choice(len(faces), size=args.samples, p=area/area.sum())
    ab = rng.random((len(ids),2)); flip = ab.sum(axis=1) > 1; ab[flip] = 1-ab[flip]
    tri = faces[ids]
    samples = tri[:,0] + ab[:,0,None]*(tri[:,1]-tri[:,0]) + ab[:,1,None]*(tri[:,2]-tri[:,0])
    dist = cKDTree(samples).query(points, workers=-1)[0]
    cells = np.floor(points[:,:2]).astype(np.int64)
    lower = np.floor(vertices[:,:2].min(axis=0)).astype(int)
    upper = np.ceil(vertices[:,:2].max(axis=0)).astype(int)
    grid = []
    for y in range(int(upper[1])-1, int(lower[1])-1, -1):
        grid.append({'y_m':y, 'counts':[int(np.count_nonzero((cells[:,0]==x)&(cells[:,1]==y))) for x in range(int(lower[0]),int(upper[0]))]})
    result = {
        'scope':'simulation ground-truth-assisted point cloud; approximate surface-sampling consistency, not real localization accuracy or complete coverage',
        'pcd':str(args.pcd.resolve()), 'arena_mesh':str(args.mesh.resolve()), 'points':len(points),
        'map_bounds_m':{'min':points.min(axis=0).tolist(),'max':points.max(axis=0).tolist()},
        'mesh_bounds_m':{'min':vertices.min(axis=0).tolist(),'max':vertices.max(axis=0).tolist()},
        'mesh_samples':args.samples, 'nearest_sample_distance_m':dict(zip(('p10','median','p90','p99'),np.percentile(dist,[10,50,90,99]).tolist())),
        'fraction_points_within_0_15m_of_sampled_mesh':float(np.mean(dist < .15)),
        'xy_cell_size_m':1.0, 'xy_grid_x_min_m':int(lower[0]), 'xy_grid':grid,
        'note':'Empty cells mean no point returns, not automatically missing free space. Random mesh sampling is approximate and may miss small surfaces.'}
    text = json.dumps(result, indent=2, ensure_ascii=False)+'\n'
    if args.output:args.output.write_text(text)
    print(text)

if __name__ == '__main__': main()
