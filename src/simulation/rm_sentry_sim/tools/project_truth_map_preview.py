#!/usr/bin/env python3
"""Project sim truth PCD to a review-only 2D map; not a validated navigation map."""
import argparse
from pathlib import Path
import numpy as np
from PIL import Image
from audit_truth_3d_map import read_map

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('pcd',type=Path)
p.add_argument('output',type=Path,help='output basename (without extension)')
p.add_argument('--resolution',type=float,default=0.05)
a=p.parse_args()
if not np.isfinite(a.resolution) or not 0.01<=a.resolution<=0.5: p.error('resolution must be between 0.01 and 0.5 m')
pgm=a.output.with_suffix('.pgm'); yaml=a.output.with_suffix('.yaml')
if pgm.exists() or yaml.exists(): raise FileExistsError('Refusing to overwrite existing map')
points=read_map(a.pcd); r=a.resolution
origin=np.floor((points[:,:2].min(axis=0)-0.2)/r)*r
size=np.ceil((points[:,:2].max(axis=0)+0.2-origin)/r).astype(int)+1
if np.prod(size)>10_000_000: raise ValueError('Map is too large')
ij=np.floor((points[:,:2]-origin)/r).astype(int)
image=np.full((size[1],size[0]),205,dtype=np.uint8)
floor=(points[:,2]>=-0.06)&(points[:,2]<=0.04)
obstacle=(points[:,2]>0.06)&(points[:,2]<0.55)
image[ij[floor,1],ij[floor,0]]=254
image[ij[obstacle,1],ij[obstacle,0]]=0
a.output.parent.mkdir(parents=True,exist_ok=True)
Image.fromarray(np.flipud(image)).save(pgm)
yaml.write_text(f'image: {pgm.name}\nresolution: {r}\norigin: [{origin[0]:.6f}, {origin[1]:.6f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
print(f'Preview only; floor cells={np.sum(image==254)}, obstacle cells={np.sum(image==0)}, unknown cells={np.sum(image==205)}; {pgm} {yaml}')
