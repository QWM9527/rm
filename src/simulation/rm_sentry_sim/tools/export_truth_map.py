#!/usr/bin/env python3
"""Export a sim_odom truth-assisted PCD as colored PLY and an explanatory PNG."""
import argparse
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from audit_truth_3d_map import read_map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('output_base', type=Path, help='New output path without extension')
    args = parser.parse_args()
    ply = args.output_base.with_suffix('.ply')
    png = args.output_base.with_suffix('.png')
    if ply.exists() or png.exists():
        raise FileExistsError('Output already exists; choose a new output base')
    points = read_map(args.pcd)
    zmin, zmax = float(points[:,2].min()), float(points[:,2].max())
    zspan = max(zmax-zmin, 1e-6)
    rgb = (plt.get_cmap('viridis')((points[:,2]-zmin)/zspan)[:,:3]*255).astype(np.uint8)
    structured = np.empty(len(points), dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('red','u1'),('green','u1'),('blue','u1')])
    for i, field in enumerate(('x','y','z')): structured[field] = points[:,i]
    for i, field in enumerate(('red','green','blue')): structured[field] = rgb[:,i]
    header = ('ply\nformat binary_little_endian 1.0\n'
              'comment Simulation map: Gazebo ground-truth odometry, frame sim_odom\n'
              'comment Generic simulated lidar; not real localization\n'
              f'element vertex {len(points)}\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with ply.open('xb') as stream:
        stream.write(header.encode('ascii')); stream.write(structured.tobytes())
    fig=plt.figure(figsize=(14,6.2),constrained_layout=True)
    ax=fig.add_subplot(121,projection='3d')
    floor=points[:,2] < .06
    ax.scatter(points[floor,0],points[floor,1],points[floor,2],s=.8,c='#b4bdc3',alpha=.22,rasterized=True)
    cloud=ax.scatter(points[~floor,0],points[~floor,1],points[~floor,2],c=points[~floor,2],s=2,cmap='viridis',vmin=zmin,vmax=zmax,rasterized=True)
    ax.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)',title='3D simulated point cloud')
    extent=np.ptp(points,axis=0);ax.set_box_aspect((max(extent[0],1),max(extent[1],1),max(extent[2]*3,1)))
    ax.view_init(elev=30,azim=-58)
    top=fig.add_subplot(122);top.scatter(points[:,0],points[:,1],c=points[:,2],s=1,cmap='viridis',vmin=zmin,vmax=zmax,rasterized=True)
    top.set_aspect('equal');top.set(xlabel='X (m)',ylabel='Y (m)',title='Top view');top.grid(alpha=.25)
    fig.colorbar(cloud,ax=[ax,top],shrink=.65,label='Height in sim_odom (m)')
    fig.suptitle('Ground-truth-assisted simulation map — vertical scale exaggerated in 3D',fontsize=12)
    try:
        with png.open('xb') as stream:fig.savefig(stream,format='png',dpi=150)
    finally:plt.close(fig)
    print(f'Exported {len(points)} points to {ply} and {png}; floor points retained in PLY')

if __name__ == '__main__':main()
