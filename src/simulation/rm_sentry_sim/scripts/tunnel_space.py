"""Observed-point rejection checks. Empty space remains unknown without rays."""
import numpy as np


def check_swept_box(points, start, end, width, length, height, floor_z=0., margin=.03, floor_tolerance=.05):
    values=np.asarray([*start,*end,width,length,height,floor_z,margin,floor_tolerance])
    if not np.isfinite(values).all() or min(width,length,height)<=0 or margin<0:
        raise ValueError('Invalid envelope')
    points=np.asarray(points,dtype=float).reshape(-1,3)
    points=points[np.isfinite(points).all(axis=1)]
    start=np.asarray(start,dtype=float);end=np.asarray(end,dtype=float)
    delta=end-start;distance=float(np.linalg.norm(delta))
    axis=delta/distance if distance>1e-9 else np.array([1.,0.])
    lateral=np.array([-axis[1],axis[0]])
    relative=points[:,:2]-start
    along=relative@axis;across=relative@lateral
    inside=(along>=-length/2-margin)&(along<=distance+length/2+margin)&(np.abs(across)<=width/2+margin)
    inside&=(points[:,2]>floor_z+floor_tolerance)&(points[:,2]<=floor_z+height+margin)
    hits=points[inside]
    return dict(status='blocked' if len(hits) else 'unknown',collision_points=len(hits),
                examples=hits[:5].tolist(),clear=False,
                reason='observed_points_intersect_envelope' if len(hits) else 'no_ray_free_space_evidence')


def annotate_spaces(candidates, points, width=.61, length=.60, folded_height=.25, unfolded_height=.65, margin=.03):
    for c in candidates:
        proposal=c['approach_proposal']
        c['space_checks']=None
        if proposal is None:continue
        a,b=proposal['endpoints_xy']
        # Full-height swept bounding prism is conservative, not a CAD sweep.
        # Both sides checked because approach direction is not selected yet.
        c['space_checks']=dict(
            folded_passage=check_swept_box(points,a,b,width,length,folded_height,c['floor_z'],margin),
            unfold_at_a=check_swept_box(points,a,a,np.hypot(width,length),np.hypot(width,length),unfolded_height,c['floor_z'],margin),
            unfold_at_b=check_swept_box(points,b,b,np.hypot(width,length),np.hypot(width,length),unfolded_height,c['floor_z'],margin),
            envelope='configured bounding prism; flat chassis; no roll/pitch or CAD sweep')
    return candidates
