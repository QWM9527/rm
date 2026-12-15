#!/usr/bin/env python3
"""Review a projected map against horizontal slices of the simulated arena mesh."""
import argparse,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from scipy.ndimage import binary_dilation
from audit_truth_3d_map import read_mesh
import yaml

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('map_yaml',type=Path)
p.add_argument('--mesh',type=Path,default=Path(__file__).resolve().parents[1]/'meshes/rmul2027_arena.obj')
p.add_argument('--output',type=Path,required=True)
a=p.parse_args(); config=yaml.safe_load(a.map_yaml.read_text()); res=float(config['resolution']); origin=config['origin']
img=np.asarray(Image.open(a.map_yaml.parent/config['image']).convert('L')); height,width=img.shape
_,tris=read_mesh(a.mesh); overlay=Image.new('1',(width,height),0); draw=ImageDraw.Draw(overlay)
def pixel(v): return (int(round((v[0]-origin[0])/res)),height-1-int(round((v[1]-origin[1])/res)))
counts={}
for z in (0.08,0.15,0.25,0.35):
    count=0
    for tri in tris:
        hits=[]
        for i in range(3):
            u,v=tri[i],tri[(i+1)%3]
            if (u[2]<=z<v[2]) or (v[2]<=z<u[2]):hits.append(u+(v-u)*(z-u[2])/(v[2]-u[2]))
        if len(hits)==2:draw.line((pixel(hits[0]),pixel(hits[1])),fill=1,width=1);count+=1
    counts[str(z)]=count
expected=np.asarray(overlay,dtype=bool);occupied=img<50; free=img>240
near=binary_dilation(occupied,iterations=2)
missing=expected & ~near
report={'scope':'Approximate mesh slice comparison only; not proof of safety or coverage', 'slice_heights_m':[.08,.15,.25,.35], 'segments':counts,'mesh_slice_cells':int(expected.sum()),'slice_cells_without_occupied_within_0_1m':int(missing.sum()),'of_these_marked_free':int((missing&free).sum()),'of_these_unknown':int((missing&~free).sum())}
rgb=np.stack([img,img,img],axis=2);rgb[missing]=[255,50,50];rgb[expected&near]=[30,180,70]
a.output.parent.mkdir(parents=True,exist_ok=True)
if a.output.with_suffix('.png').exists() or a.output.with_suffix('.json').exists():raise FileExistsError('Refusing to overwrite report')
Image.fromarray(rgb).resize((width*3,height*3),Image.Resampling.NEAREST).save(a.output.with_suffix('.png'))
a.output.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
