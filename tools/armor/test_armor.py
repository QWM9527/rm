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


def test_corner_stability_and_reset():
    from geometry import stabilize
    q = np.float32([[0,0],[40,0],[40,40],[0,40]])
    np.testing.assert_allclose(stabilize(q, np.roll(q, 1, axis=0),40), q)
    noisy = q.copy()
    noisy[0] += [6,0]
    assert np.linalg.norm(stabilize(q,noisy,40)-q) < 1
    np.testing.assert_allclose(stabilize(q,q+50,40), q+50)
    assert stabilize(q,None,40) is None
    np.testing.assert_allclose(stabilize(None,noisy,40), noisy)


def test_corner_deadband_does_not_freeze_slow_motion():
    from geometry import stabilize
    q = np.float32([[0,0],[40,0],[40,40],[0,40]])
    filtered = q.copy()
    for i in range(1,41):
        moved = q + [i*.25,0]
        filtered = stabilize(filtered,moved,40)
        if i == 3:
            np.testing.assert_allclose(filtered,q)
    assert np.max(abs(filtered-moved)) < 1.5


def test_intensity_edge_refinement():
    from geometry import refine_border
    # Pixel coverage of a square with outer boundaries between pixels.
    axis = np.arange(48, dtype=np.float32)
    covered = np.clip(np.minimum(axis-10.25, 32.75-axis)+.5, 0, 1)
    image = (covered[:,None]*covered[None,:]*240).astype(np.uint8)
    image[15:29,15:29] = 0
    image = cv.GaussianBlur(image, (5,5), .8)
    truth = np.float32([[10.25,10.25],[32.75,10.25],[32.75,32.75],[10.25,32.75]])
    seed = np.float32([[11,11],[32,11],[32,32],[11,32]])
    result = refine_border(seed, image)
    np.testing.assert_allclose(result, truth, atol=.25)
    np.testing.assert_array_equal(refine_border(seed, np.zeros_like(image)), seed)
    np.testing.assert_array_equal(refine_border(seed-10, image), seed-10)
