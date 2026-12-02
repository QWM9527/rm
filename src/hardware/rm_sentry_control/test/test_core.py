import math
from rm_sentry_control.core import Guard,Decoder,encode

def ready():
    g=Guard();g.enabled=True;g.estop=False;g.feedback_at=1.;g.command_update((2.,2.,2.),1.);return g

def test_fail_closed():
    g=Guard();g.command_update((1.,0.,0.),1.)
    assert g.sample(1.,0.02)==(0.,0.,0.)
    g=ready();assert g.sample(1.,.02)[0]>0
    assert g.sample(2.,.02)==(0.,0.,0.)

def test_invalid_and_feedback_loss():
    g=ready();g.command_update((math.nan,0.,0.),1.);assert g.sample(1.,.02)==(0.,0.,0.)
    g=ready();g.feedback_at=0.;assert g.sample(1.,.02)==(0.,0.,0.)

def test_limits_and_estop():
    g=ready()
    for i in range(100):
        t=1+i*.02;g.command_update((2.,2.,2.),t);g.feedback_at=t;v=g.sample(t,.02)
    assert math.hypot(*v[:2])<=.500001 and v[2]<=.8
    g.estop=True;assert g.sample(t,.02)==(0.,0.,0.)

def test_stream_crc_resync():
    good=encode(2,42,(.1,-.2,.3));bad=bytearray(good);bad[8]^=1
    d=Decoder();assert not d.feed(b'noise'+bad+good[:8])
    packets=d.feed(good[8:]+good)
    assert len(packets)==2 and packets[0][1]==42
    assert abs(packets[0][2][1]+.2)<1e-6
