"""Conservative floor-referenced overhead candidates; not free-space proof."""
import numpy as np

def detect(points, cell=.1, floor_z=0., floor_tolerance=.05,
           folded_height=.25, unfolded_height=.65, margin=.03,
           floor_support_radius=1.0, min_observed_cells=12,
           min_observed_span_m=.2, min_rectangular_coverage=.7):
    if not (cell > 0 and floor_tolerance > 0 and 0 < folded_height < unfolded_height and margin >= 0
            and floor_support_radius > 0 and min_observed_cells > 0 and min_observed_span_m > 0
            and 0 < min_rectangular_coverage <= 1):
        raise ValueError('Invalid geometry parameters')
    xyz=np.asarray(points,dtype=float).reshape(-1,3)
    xyz=xyz[np.isfinite(xyz).all(axis=1)]
    buckets={}
    for x,y,z in xyz:
        key=(int(np.floor(x/cell)),int(np.floor(y/cell)))
        buckets.setdefault(key,[]).append(z)
    floor_cells={};roof_cells={}
    for key,values in buckets.items():
        z=np.asarray(values)
        floor=z[np.abs(z-floor_z)<=floor_tolerance]
        # Cells with low vertical returns are walls/obstacles, not openings.
        if np.any((z>floor_z+floor_tolerance)&(z<floor_z+.12)):continue
        overhead=z[(z>=floor_z+.12)&(z<floor_z+unfolded_height+margin)]
        if len(floor)>=2:floor_cells[key]=float(floor.max())
        # Do not require floor points in the same cell: a low ceiling often
        # occludes the floor directly below it from a single viewpoint. Floor
        # support is checked near the candidate component below.
        if len(overhead)>=2:
            # Extremes deliberately retain small obstacles; no percentile removal.
            roof_cells[key]=(float(overhead.min()),None)
    if not floor_cells:return []
    floor_keys=list(floor_cells)
    floor_centers=(np.asarray(floor_keys,dtype=float)+.5)*cell
    floor_values=np.asarray([floor_cells[k] for k in floor_keys],dtype=float)
    pending=set(roof_cells);out=[]
    while pending:
        todo=[pending.pop()];component=[]
        while todo:
            k=todo.pop();component.append(k)
            for n in ((k[0]-1,k[1]),(k[0]+1,k[1]),(k[0],k[1]-1),(k[0],k[1]+1)):
                if n in pending and abs(roof_cells[n][0]-roof_cells[k][0])<.05:
                    pending.remove(n);todo.append(n)
        if len(component)<min_observed_cells:continue
        keys=np.asarray(component);lo=keys.min(axis=0);hi=keys.max(axis=0)
        coverage=len(component)/int(np.prod(hi-lo+1))
        if min(hi-lo+1)*cell<min_observed_span_m or coverage<min_rectangular_coverage:continue
        centers=(keys+.5)*cell
        center=centers.mean(axis=0)
        support=np.hypot(floor_centers[:,0]-center[0],floor_centers[:,1]-center[1])
        supported=support<=floor_support_radius
        if not np.any(supported):continue
        floor_ref=float(floor_values[supported].max())
        roof_z=min(roof_cells[k][0] for k in component)
        gap=roof_z-floor_ref
        proposal=None
        if len(keys)>=6:
            vals,vecs=np.linalg.eigh(np.cov(centers.T))
            # A beam's long observed axis suggests a transverse approach.
            # Near-square or incomplete regions do not establish direction.
            if vals[1]>1.5*max(vals[0],1e-9):
                direction=vecs[:,0]
                if direction[np.argmax(np.abs(direction))]<0:direction=-direction
                half_depth=float(np.max(np.abs((centers-center)@direction)))+cell/2
                distance=half_depth+.5
                proposal=dict(axis_xy=direction.tolist(),
                    endpoints_xy=[(center-direction*distance).tolist(),(center+direction*distance).tolist()],
                    observed_span_m=float(np.ptp((centers-center)@vecs[:,1])+cell),
                    status='unverified_bidirectional_approach',
                    reason='Roof shape hypothesis only; endpoints and side clearance not checked')
        out.append(dict(approach_proposal=proposal,bounds_xy=[float(lo[0]*cell),float((hi[0]+1)*cell),float(lo[1]*cell),float((hi[1]+1)*cell)],
            min_observed_clearance=gap,observed_cells=len(component),
            rectangular_coverage=coverage,
            floor_z=floor_ref,roof_z=roof_z,
            floor_support_distance_m=float(support[supported].min()),
            height_class='insufficient' if gap<folded_height+margin else 'fold_required',
            passage_clear=False,unfold_clear=False))
    return sorted(out,key=lambda c:c['bounds_xy'])
