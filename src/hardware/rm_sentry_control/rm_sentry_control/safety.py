"""Independent tunnel safety policy. Progress requires explicit observations, never elapsed time alone."""
import math

class TunnelFSM:
    states=('NORMAL','APPROACH_TUNNEL','ALIGN','FOLD_WHILE_MOVING','STOP_AND_FOLD','VERIFY_FOLDED','PASS_TUNNEL','EXIT_AND_UNFOLD','VERIFY_READY','SAFE_STOP')
    def __init__(self, timeout=10., moving_fold=False):
        self.moving_fold=moving_fold
        self.state='SAFE_STOP';self.reason='startup';self.entered=0.;self.timeout=timeout
    def transition(self,state,now):
        self.state=state;self.entered=now
    def step(self,now,healthy,request,aligned,stopped,folded,unfolded,clear,exit_seen,interlock,fault,reset=False,entry_safe=False):
        if (not healthy or fault or not interlock
                or (self.state in ('NORMAL','APPROACH_TUNNEL','ALIGN') and not unfolded)
                or (self.state=='PASS_TUNNEL' and not folded)
                or (self.state=='FOLD_WHILE_MOVING' and (not aligned or not entry_safe))
                or (self.state in ('STOP_AND_FOLD','VERIFY_FOLDED','EXIT_AND_UNFOLD','VERIFY_READY') and not stopped)):
            self.transition('SAFE_STOP',now);self.reason='health/interlock fault';return self.state
        if self.state=='SAFE_STOP':
            if reset and unfolded:
                self.transition('NORMAL',now);self.reason='ready'
            return self.state
        if self.state!='NORMAL' and (not clear or now-self.entered>self.timeout):
            self.transition('SAFE_STOP',now);self.reason='blocked/timeout';return self.state
        next_state=None
        if self.state=='NORMAL' and request: next_state='APPROACH_TUNNEL'
        elif self.state=='APPROACH_TUNNEL' and aligned: next_state='ALIGN'
        elif self.state=='ALIGN' and aligned and self.moving_fold and entry_safe: next_state='FOLD_WHILE_MOVING'
        elif self.state=='ALIGN' and aligned and stopped and not self.moving_fold: next_state='STOP_AND_FOLD'
        elif self.state=='FOLD_WHILE_MOVING' and folded: next_state='PASS_TUNNEL'
        elif self.state=='STOP_AND_FOLD' and stopped: next_state='VERIFY_FOLDED'
        elif self.state=='VERIFY_FOLDED' and folded and stopped: next_state='PASS_TUNNEL'
        elif self.state=='PASS_TUNNEL' and exit_seen and stopped: next_state='EXIT_AND_UNFOLD'
        elif self.state=='EXIT_AND_UNFOLD' and stopped: next_state='VERIFY_READY'
        elif self.state=='VERIFY_READY' and unfolded: next_state='NORMAL'
        if next_state: self.transition(next_state,now)
        return self.state
    @property
    def motion_permitted(self): return self.state in ('NORMAL','APPROACH_TUNNEL','ALIGN','FOLD_WHILE_MOVING','PASS_TUNNEL')
    @property
    def fold_requested(self): return self.state in ('STOP_AND_FOLD','VERIFY_FOLDED','FOLD_WHILE_MOVING')
    @property
    def unfold_requested(self): return self.state in ('EXIT_AND_UNFOLD','VERIFY_READY')

class OmniGeometry:
    """General Swedish-free omni wheel: rolling direction projected onto body twist.
    Angles are wheel driving tangent directions, not roller angles or a mecanum formula.
    """
    def __init__(self, xs, ys, angles, radii, ratios, max_motor_rad_s):
        if any(len(a)!=4 for a in (xs,ys,angles,radii,ratios)):
            raise ValueError('exactly four measured wheels required')
        if not all(math.isfinite(v) for a in (xs,ys,angles,radii,ratios) for v in a):raise ValueError('nonfinite geometry')
        if min(*radii,*ratios,max_motor_rad_s)<=0:raise ValueError('positive radii, ratios and motor limit required')
        self.rows=[(math.cos(a)*g/r,math.sin(a)*g/r,(-y*math.cos(a)+x*math.sin(a))*g/r) for x,y,a,r,g in zip(xs,ys,angles,radii,ratios)]
        a,b,c=self.rows[:3]
        det=a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
        if abs(det)<1e-6:raise ValueError('wheel geometry does not span planar motion')
        self.limit=max_motor_rad_s
    def motors(self,v):return tuple(sum(a*b for a,b in zip(row,v)) for row in self.rows)
    def constrain(self,v):
        scale=min(1.,self.limit/max(max(abs(w) for w in self.motors(v)),1e-9))
        return tuple(x*scale for x in v)
