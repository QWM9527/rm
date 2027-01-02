import cv2 as cv
import numpy as np
from multi import Detection, MultiTracker


def test_crossing_and_occlusion():
    m = MultiTracker(fps=30)
    def panel(x):
        return Detection('red','1',.9,np.array([x,50.,20.,20.]))
    for i in range(11):
        ds = [panel(10+8*i),panel(90-8*i)]
        if i in (4,5):
            ds = ds[1:]
        visible = m.associate(ds[::-1] if i%2 else ds)
        if i in (4,5):
            assert [t.uid for t in visible] == [2]
    assert {t.uid:t.det.box[0] for t in visible} == {1:90,2:10}
    for _ in range(m.limit+1):
        assert not m.associate([])
    assert not m.tracks


def test_multi_frame():
    m = MultiTracker()
    f = np.zeros((120,430,3),np.uint8)
    for i in range(4):
        a = np.zeros((90,90),np.uint8)
        cv.rectangle(a,(19,19),(70,70),240,3)
        glyph = cv.normalize(m.templates[i],None,0,255,cv.NORM_MINMAX)
        a[28:62,28:62] = cv.resize(glyph,(34,34))
        f[15:105,100*i:100*i+90,2 if i%2 else 0] = a
    for _ in range(3):
        tracks = m.update(f)
    assert len(tracks) == 4
    assert {(t.det.color,t.det.label) for t in tracks} == {
        ('blue','1'),('red','3'),('blue','base'),('red','outpost')}


def test_prediction_motion_stop_and_reacquisition():
    m = MultiTracker(fps=30)
    def update(x):
        return m.associate([Detection('red','1',.9,np.array([x,50.,20.,20.]))])
    for x in range(10,51,8):
        t = update(x)[0] if x >= 26 else update(x)
    np.testing.assert_allclose(t.forecast(30), [24, 0])
    assert t.forecast(30,0) is None
    assert update(50)[0].forecast(30) is None
    assert not m.associate([])
    assert update(52)[0].forecast(30) is None
    for x in [44,36,28,20]:
        t = update(x)[0]
    assert t.forecast(30)[0] < 0
    assert update(28)[0].forecast(30) is None
