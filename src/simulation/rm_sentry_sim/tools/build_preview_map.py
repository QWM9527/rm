#!/usr/bin/env python3
"""Create a conservative preview from arena mesh intersection at z=0.25 m.

This is an approximate fixed-height geometric slice, not a navigability map.
Areas disconnected from the initial pose are unknown, not automatically free.
"""
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import binary_propagation

root = Path(__file__).resolve().parents[1]
source = root/'meshes/rmul2027_arena.obj'
vertices, faces = [], []
with source.open() as f:
    for line in f:
        if line.startswith('v '): vertices.append(tuple(map(float,line.split()[1:4])))
        if line.startswith('f '): faces.append([int(i.split('/')[0])-1 for i in line.split()[1:]])
triangles=np.asarray(vertices)[np.asarray(faces)]
resolution=0.05; origin=(-6.5,-4.5); width=260; height=180; slice_z=0.25
im=Image.new('1',(width,height),0); draw=ImageDraw.Draw(im)
def pixel(point):
    return (int(round((point[0]-origin[0])/resolution)), height-1-int(round((point[1]-origin[1])/resolution)))
segments=0
for triangle in triangles:
    hits=[]
    for i in range(3):
        a,b=triangle[i],triangle[(i+1)%3]
        if (a[2] <= slice_z < b[2]) or (b[2] <= slice_z < a[2]):
            hits.append(a+(b-a)*(slice_z-a[2])/(b[2]-a[2]))
    if len(hits)==2:
        draw.line((pixel(hits[0]),pixel(hits[1])),fill=1,width=1);segments+=1
blocked=np.asarray(im,dtype=bool)
seed=np.zeros((height,width),bool); x,y=pixel((-4,-2))
if blocked[y,x]: raise RuntimeError('Robot start is blocked in preview map')
seed[y,x]=True
free=binary_propagation(seed,mask=~blocked)
# Unknown=205, free=254, occupied=0 in ROS map_server's standard convention.
image=np.full((height,width),205,dtype=np.uint8); image[free]=254; image[blocked]=0
out=root/'maps';out.mkdir(parents=True,exist_ok=True)
Image.fromarray(image).save(out/'arena_preview.pgm')
(out/'arena_preview.yaml').write_text('image: arena_preview.pgm\nresolution: 0.05\norigin: [-6.5, -4.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
print(f'Generated {width}x{height} preview, {segments} cross-section segments; free={free.sum()}, occupied={blocked.sum()}')
