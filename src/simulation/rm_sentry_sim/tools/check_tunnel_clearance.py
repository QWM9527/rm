#!/usr/bin/env python3
"""Estimate visual envelopes for a known simulated low ceiling; not collision proof."""
import argparse,json,sys
from pathlib import Path
import numpy as np
from gimbal_kinematics import GimbalKinematics

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--floor-z',type=float,required=True)
p.add_argument('--ceiling-z',type=float,required=True)
p.add_argument('--chassis-z',type=float,required=True,help='assumed chassis origin above world zero, metres')
p.add_argument('--margin',type=float,default=.03,help='minimum desired vertical margin in metres')
p.add_argument('--fold-deg',type=float,default=80.)
p.add_argument('--yaw-deg',type=float,default=0.)
p.add_argument('--output',type=Path)
a=p.parse_args()
if not all(np.isfinite(v) for v in (a.floor_z,a.ceiling_z,a.chassis_z,a.margin,a.fold_deg,a.yaw_deg)) or a.margin<0 or not 0<=a.fold_deg<=80 or abs(a.yaw_deg)>5 or a.ceiling_z<=a.floor_z:
    p.error('invalid heights, margin or fold angle')
root=Path(__file__).resolve().parents[1]
mount=np.asarray(json.loads((root/'assembly35/manifest.json').read_text())['gimbal_to_chassis_matrix'])
parts=json.loads((root/'gimbal_preview/parts_manifest.json').read_text())['groups']
fixed=json.loads((root/'assembly35/manifest.json').read_text())['groups']
kin=GimbalKinematics(root/'gimbal_preview/gimbal_kinematics.json')
transforms={str(angle):kin.solve(a.yaw_deg,angle,0,enforce_limits=False) for angle in (0.,a.fold_deg)}
bounds={key:[] for key in transforms}
def vertices(path):
    with path.open() as f:return np.asarray([list(map(float,s.split()[1:4])) for s in f if s.startswith('v ')],dtype=float)
for item in fixed:
    v=vertices(root/'assembly35/meshes'/item['file'])
    if v.size:
        for entries in bounds.values():entries.append((v.min(0),v.max(0)))
for item in parts:
    if item['body']=='G04':continue
    v=vertices(root/'gimbal_preview/parts'/item['file'])
    if not v.size:continue
    for key,all_transforms in transforms.items():
        m=mount@all_transforms[item['body']];w=v@m[:3,:3].T+m[:3,3]
        bounds[key].append((w.min(0),w.max(0)))
profiles={}
for key,entries in bounds.items():
    lo=np.min([e[0] for e in entries],axis=0);hi=np.max([e[1] for e in entries],axis=0)
    top=float(hi[2]+a.chassis_z);clearance=float(a.ceiling_z-top)
    profiles[key]={'chassis_bounds_min_m':lo.tolist(),'chassis_bounds_max_m':hi.tolist(),
        'assumed_top_world_z_m':top,'ceiling_margin_m':clearance,'meets_requested_margin':clearance>=a.margin}
report={'scope':'Ideal visual envelope, level chassis, known ceiling; not physical collision validation',
        'assumptions':{'floor_z_m':a.floor_z,'ceiling_z_m':a.ceiling_z,'chassis_z_m':a.chassis_z,'yaw_deg':a.yaw_deg,'required_margin_m':a.margin},
        'clear_opening_height_m':a.ceiling_z-a.floor_z,'profiles_by_fold_degrees':profiles,
        'limitations':['No dynamic motion, self-collision, sensor uncertainty, suspension travel, side clearance or other obstacles',
                       '80 degree motion is beyond the source 30 degree range and unverified on hardware']}
text=json.dumps(report,indent=2,ensure_ascii=False)+'\n'
if a.output:
    if a.output.exists():raise FileExistsError('Refusing to overwrite existing report')
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(text)
print(text)
