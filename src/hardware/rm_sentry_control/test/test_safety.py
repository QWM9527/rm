import math
import pytest
from rm_sentry_control.safety import TunnelFSM,OmniGeometry

def advance(f,now,**kwargs):
    d=dict(healthy=True,request=False,aligned=False,stopped=True,folded=False,unfolded=True,clear=True,exit_seen=False,interlock=True,fault=0,reset=False);d.update(kwargs)
    return f.step(now,**d)

def test_tunnel_handshakes_and_fault():
    f=TunnelFSM();assert not f.motion_permitted
    assert advance(f,0,reset=True)=='NORMAL'
    assert advance(f,1,request=True)=='APPROACH_TUNNEL'
    assert advance(f,2,aligned=True)=='ALIGN'
    assert advance(f,3,aligned=True,stopped=False)=='ALIGN'
    assert advance(f,4,aligned=True)=='STOP_AND_FOLD';assert f.fold_requested and not f.motion_permitted
    assert advance(f,5)=='VERIFY_FOLDED'
    assert advance(f,6)=='VERIFY_FOLDED'
    assert advance(f,7,folded=True)=='PASS_TUNNEL'
    assert advance(f,8,folded=True,exit_seen=True)=='EXIT_AND_UNFOLD';assert f.unfold_requested
    assert advance(f,9)=='VERIFY_READY'
    assert advance(f,10)=='NORMAL'
    assert advance(f,11,healthy=False)=='SAFE_STOP'
    assert advance(f,12)=='SAFE_STOP'

def test_tunnel_blocked_timeout_and_reset():
    f=TunnelFSM(timeout=1);advance(f,0,reset=True);advance(f,.1,request=True)
    assert advance(f,2)=='SAFE_STOP'
    assert advance(f,3,reset=True,unfolded=False)=='SAFE_STOP'
    advance(f,4,reset=True);advance(f,4.1,request=True)
    assert advance(f,4.2,clear=False)=='SAFE_STOP'

def test_omni_projection_and_motor_limit():
    # Synthetic tangential omni geometry, NOT production calibration.
    angles=[3*math.pi/4,5*math.pi/4,7*math.pi/4,math.pi/4]
    g=OmniGeometry([.2,-.2,-.2,.2],[.2,.2,-.2,-.2],angles,[.05]*4,[19.]*4,50.)
    assert len(g.motors((0.,1.,0.)))==4
    v=g.constrain((1.,1.,2.));assert max(map(abs,g.motors(v)))<=50.000001
    with pytest.raises(ValueError):OmniGeometry([0.]*4,[0.]*4,[0.]*4,[.05]*4,[19.]*4,50.)

def test_moving_fold_does_not_require_stop():
    f=TunnelFSM(moving_fold=True)
    advance(f,0,reset=True);advance(f,1,request=True);advance(f,2,aligned=True,stopped=False)
    assert advance(f,3,aligned=True,stopped=False,entry_safe=True)=='FOLD_WHILE_MOVING'
    assert f.motion_permitted and f.fold_requested
    assert advance(f,4,aligned=True,stopped=False,entry_safe=True,unfolded=False)=='FOLD_WHILE_MOVING'
    assert advance(f,5,aligned=True,stopped=False,entry_safe=True,unfolded=False,folded=True)=='PASS_TUNNEL'

def test_moving_fold_entry_boundary_stops_unfinished_fold():
    f=TunnelFSM(moving_fold=True)
    advance(f,0,reset=True);advance(f,1,request=True);advance(f,2,aligned=True)
    advance(f,3,aligned=True,entry_safe=True)
    assert advance(f,4,aligned=True,entry_safe=False,stopped=False,unfolded=False)=='SAFE_STOP'
    assert not f.motion_permitted
