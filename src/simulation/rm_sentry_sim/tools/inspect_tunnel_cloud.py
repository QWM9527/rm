#!/usr/bin/env python3
"""Estimate floor and overhead heights in a user-selected simulation PCD region.

This is an offline review of an explicitly selected region, not automatic
tunnel detection or proof that the opening is clear.
"""
import argparse,json
from pathlib import Path
import numpy as np
from audit_truth_3d_map import read_map

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('pcd',type=Path);p.add_argument('--roi',type=float,nargs=4,required=True,metavar=('XMIN','XMAX','YMIN','YMAX'))
p.add_argument('--floor-band',type=float,nargs=2,default=(-.06,.06))
p.add_argument('--overhead-band',type=float,nargs=2,default=(.14,.4))
p.add_argument('--cell-size',type=float,default=.05);p.add_argument('--output',type=Path)
a=p.parse_args();xmin,xmax,ymin,ymax=a.roi
if not all(np.isfinite(v) for v in (*a.roi,*a.floor_band,*a.overhead_band,a.cell_size)) or not xmin<xmax or not ymin<ymax or not a.floor_band[0]<a.floor_band[1]<a.overhead_band[0]<a.overhead_band[1] or not .01<=a.cell_size<=.5:
    p.error('invalid region or height bands')
pts=read_map(a.pcd);inside=(pts[:,0]>=xmin)&(pts[:,0]<xmax)&(pts[:,1]>=ymin)&(pts[:,1]<ymax);xyz=pts[inside]
if not len(xyz):raise ValueError('No points in selected region')
floor=(xyz[:,2]>=a.floor_band[0])&(xyz[:,2]<=a.floor_band[1]);roof=(xyz[:,2]>=a.overhead_band[0])&(xyz[:,2]<=a.overhead_band[1])
if np.count_nonzero(floor)<10 or np.count_nonzero(roof)<10:raise ValueError('Insufficient floor or overhead points')
indices=np.floor((xyz[:,:2]-[xmin,ymin])/a.cell_size).astype(int)
def cells(mask):return {tuple(v) for v in indices[mask]}
fc,rc=cells(floor),cells(roof);both=fc&rc;nx=int(np.ceil((xmax-xmin)/a.cell_size));ny=int(np.ceil((ymax-ymin)/a.cell_size));total=nx*ny
floor_high=float(np.quantile(xyz[floor,2],.95));ceiling_low=float(np.quantile(xyz[roof,2],.05))
report={'scope':'Offline selected-region point-cloud inspection only; not collision proof or automatic detection',
        'pcd':str(a.pcd.resolve()),'roi_xy_m':a.roi,'cell_size_m':a.cell_size,'floor_points':int(floor.sum()),
        'overhead_points':int(roof.sum()),'total_cells':total,'cells_with_floor_and_overhead':len(both),
        'floor_median_z_m':float(np.median(xyz[floor,2])),'floor_95th_z_m':floor_high,
        'overhead_median_z_m':float(np.median(xyz[roof,2])),'overhead_5th_z_m':ceiling_low,
        'conservative_band_gap_m':ceiling_low-floor_high,
        'limitations':['ROI and height bands supplied by operator','single global quantile, not per-cell clearance',
                       'missing/occluded surfaces, side walls, calibration, and moving obstacles are not resolved',
                       'source PCD uses Gazebo truth-assisted mapping']}
text=json.dumps(report,indent=2)+'\n'
if a.output:
    if a.output.exists():raise FileExistsError('Refusing to overwrite existing report')
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(text)
print(text)
