"""Simulation-only passage plan derived from observed overhead candidates.

This module does not grant clearance and does not verify free space. It only
turns a detected overhead candidate into an approach axis and straight passage
waypoints. Acceptance of an 'insufficient' candidate is an explicit test
assumption supplied by the caller (`assume_passable_at_80`).
"""
import math

def _point(value):
    if not isinstance(value,(list,tuple)) or len(value)!=2:
        raise ValueError('expected a two-dimensional point')
    x,y=float(value[0]),float(value[1])
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError('non-finite point')
    return x,y

def plan_passage(candidate,robot_xy,standoff=0.80,exit_standoff=None):
    """Return a line-follow passage plan for one candidate.

    `axis` is oriented from the robot's side (near) to the far side. The plan
    geometry comes from the observed candidate bounds and approach proposal.
    """
    proposal=candidate.get('approach_proposal')
    if not proposal:
        raise ValueError('candidate has no approach_proposal')
    bounds=candidate.get('bounds_xy')
    if not isinstance(bounds,(list,tuple)) or len(bounds)!=4:
        raise ValueError('candidate has no bounds_xy')
    x0,x1,y0,y1=(float(v) for v in bounds)
    axis=_point(proposal.get('axis_xy'))
    length=math.hypot(*axis)
    if not math.isfinite(length) or length<1e-6:
        raise ValueError('invalid approach axis')
    ax,ay=axis[0]/length,axis[1]/length
    rx,ry=_point(robot_xy)
    cx,cy=(x0+x1)/2.,(y0+y1)/2.
    if exit_standoff is None:exit_standoff=standoff
    if not all(math.isfinite(v) for v in (x0,x1,y0,y1,cx,cy,standoff,exit_standoff)) or standoff<0. or exit_standoff<0.:
        raise ValueError('invalid candidate bounds or standoff')
    # Orient the axis so the robot is on the negative (near) side.
    if (rx-cx)*ax+(ry-cy)*ay>0.:
        ax,ay=-ax,-ay
    corners=((x0,y0),(x0,y1),(x1,y0),(x1,y1))
    half_depth=max(abs((x-cx)*ax+(y-cy)*ay) for x,y in corners)
    px,py=-ay,ax
    half_width=max(abs((x-cx)*px+(y-cy)*py) for x,y in corners)
    near_goal=(cx-ax*(half_depth+standoff),cy-ay*(half_depth+standoff))
    far_goal=(cx+ax*(half_depth+exit_standoff),cy+ay*(half_depth+exit_standoff))
    entry=(cx-ax*half_depth,cy-ay*half_depth)
    exit_=(cx+ax*half_depth,cy+ay*half_depth)
    yaw=math.atan2(ay,ax)
    return dict(
        center=[cx,cy],axis=[ax,ay],perpendicular=[px,py],
        half_depth_m=half_depth,half_width_m=half_width,
        entry_edge=list(entry),exit_edge=list(exit_),
        near_goal=list(near_goal),far_goal=list(far_goal),
        axis_yaw_rad=yaw,standoff_m=float(standoff),exit_standoff_m=float(exit_standoff),
        bounds_xy=[x0,x1,y0,y1],
        min_observed_clearance=candidate.get('min_observed_clearance'),
        height_class=candidate.get('height_class'),
        observed_cells=candidate.get('observed_cells'),
        proposal_status=proposal.get('status'),
        space_checks=candidate.get('space_checks'),
        waypoints=[[near_goal[0],near_goal[1],yaw],[entry[0],entry[1],yaw],
                   [exit_[0],exit_[1],yaw],[far_goal[0],far_goal[1],yaw]],
        limitation='Detected geometry hull only; assumption/clearance permission is separate',
    )

def select_passage(candidates,reference_xy,robot_xy,allow_insufficient=False,
                   max_reference_distance=2.2,standoff=0.80,approach_direction=None,
                   max_lateral_offset=0.5,min_axis_alignment=0.7,min_forward_m=0.0,
                   exit_standoff=None):
    """Select the closest plausible candidate and return (plan,rejected,diagnostics)."""
    refx,refy=_point(reference_xy)
    direction=None
    if approach_direction is not None:
        dx,dy=_point(approach_direction)
        length=math.hypot(dx,dy)
        if not math.isfinite(length) or length<1e-6:
            raise ValueError('invalid approach direction')
        direction=(dx/length,dy/length)
    rejected=[];chosen=None;chosen_distance=None;diagnostics=[]
    for index,candidate in enumerate(candidates or []):
        if not isinstance(candidate,dict):
            rejected.append(dict(index=index,reason='not_an_object'));continue
        height=candidate.get('height_class')
        if height not in ('fold_required','insufficient'):
            rejected.append(dict(index=index,reason=f'height_class={height}'));continue
        if height=='insufficient' and not allow_insufficient:
            rejected.append(dict(index=index,reason='insufficient_clearance_without_assumption'));continue
        try:
            plan=plan_passage(candidate,robot_xy,standoff=standoff,exit_standoff=exit_standoff)
        except ValueError as exc:
            rejected.append(dict(index=index,reason=str(exc)));continue
        cx,cy=plan['center']
        distance=math.hypot(cx-refx,cy-refy)
        forward=lateral=None;axis_alignment=None
        if direction is not None:
            forward=(cx-refx)*direction[0]+(cy-refy)*direction[1]
            lateral=abs(-(cx-refx)*direction[1]+(cy-refy)*direction[0])
            axis_alignment=abs(plan['axis'][0]*direction[0]+plan['axis'][1]*direction[1])
        diagnostics.append(dict(index=index,center=[cx,cy],distance_to_reference_m=distance,
                                height_class=height,min_observed_clearance=plan['min_observed_clearance'],
                                forward_m=forward,lateral_m=lateral,axis_alignment=axis_alignment))
        if distance>max_reference_distance:
            rejected.append(dict(index=index,reason=f'candidate_center_too_far_from_reference:{distance:.2f}'))
            continue
        if direction is not None:
            if forward<min_forward_m:
                rejected.append(dict(index=index,reason=f'candidate_behind_approach_direction:{forward:.2f}'))
                continue
            if lateral>max_lateral_offset:
                rejected.append(dict(index=index,reason=f'candidate_lateral_offset:{lateral:.2f}'))
                continue
            if axis_alignment<min_axis_alignment:
                rejected.append(dict(index=index,reason=f'candidate_axis_misaligned:{axis_alignment:.2f}'))
                continue
        if chosen is None or distance<chosen_distance:
            chosen=plan;chosen_distance=distance
    if chosen is not None:
        chosen=dict(chosen)
        chosen['distance_to_reference_m']=chosen_distance
        if direction is not None:
            chosen['approach_forward_m']=(chosen['center'][0]-refx)*direction[0]+(chosen['center'][1]-refy)*direction[1]
            chosen['approach_lateral_m']=abs(-(chosen['center'][0]-refx)*direction[1]+(chosen['center'][1]-refy)*direction[0])
    return chosen,rejected,diagnostics
