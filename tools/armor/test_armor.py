import cv2 as cv
import numpy as np
from armor import Tracker, LABELS


def test_recognition_and_timeout():
    for label in LABELS:
        for color in ('red','blue'):
            t = Tracker(color)
            blank = np.zeros((90,90,3), np.uint8)
            f = blank.copy()
            channel = f[:,:,2 if color=='red' else 0].copy()
            cv.rectangle(channel,(19,19),(70,70),240,3)
            glyph = cv.normalize(t.templates[LABELS.index(label)],None,0,255,cv.NORM_MINMAX)
            channel[28:62,28:62] = cv.resize(glyph,(34,34))
            f[:,:,2 if color=='red' else 0] = channel
            for _ in range(3):
                row = t.update(f)
            assert row[:3] == ('locked',label,label)
            assert t.update(blank)[0] == 'missing'
            for _ in range(t.limit):
                row = t.update(blank)
            assert row[0] == 'lost' and row[4] is None


def test_perspective_and_rejection():
    import geometry as geo
    q = np.float32([[30,10],[130,30],[110,95],[18,123]])
    transform = cv.getPerspectiveTransform(geo.SQUARE,q)
    truth = cv.perspectiveTransform(np.float32([[[15.5,15.5]]]), transform)[0,0]
    fitted = geo.corners(q[::-1].copy().reshape(-1,1,2))
    np.testing.assert_allclose(geo.intersection(fitted),truth,atol=.001)
    assert np.linalg.norm(truth - (q.min(0)+q.max(0))/2) > 5
    assert geo.corners(q[:3].copy()) is None
    assert geo.corners(np.float32([[0,0],[100,0],[100,3],[0,3]])) is None


def test_filter_switch():
    from geometry import smooth
    a = np.array([10.,20.])
    assert 10 < smooth(a,a+1,25)[0] < 11
    np.testing.assert_array_equal(smooth(a,a+60,25),a+60)
