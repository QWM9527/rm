"""Perspective geometry of the illuminated border, in image pixels."""
import cv2 as cv
import numpy as np

SQUARE = np.float32([[0, 0], [31, 0], [31, 31], [0, 31]])


def corners(contour):
    hull = cv.convexHull(contour, clockwise=False)
    perimeter = cv.arcLength(hull, True)
    for fraction in (.018, .03, .045, .06):
        q = cv.approxPolyDP(hull, fraction * perimeter, True).reshape(-1, 2)
        if len(q) == 4:
            break
    if len(q) != 4 or cv.contourArea(q) < .77 * cv.contourArea(hull):
        return None
    q = q.astype(np.float32)
    sides = np.roll(q, -1, axis=0) - q
    lengths = np.linalg.norm(sides, axis=1)
    if lengths.min() < max(5, .25 * lengths.max()):
        return None
    unit = sides / lengths[:, None]
    if np.max(np.abs((unit * np.roll(unit, 1, axis=0)).sum(1))) > .8:
        return None
    # Start at the left end of the most upward-facing edge.
    return np.roll(q, -unit[:, 0].argmax(), axis=0)


def intersection(q):
    a, b, c, d = q
    t = np.linalg.solve(np.column_stack((c-a, b-d)), b-a)[0]
    return a + t * (c-a)


def rectify(channel, q):
    return cv.warpPerspective(channel, cv.getPerspectiveTransform(q, SQUARE), (32, 32))


def smooth(previous, point, height):
    if previous is None:
        return point.copy()
    delta = point - previous
    # Never interpolate through the gap between two spinning panels.
    alpha = min(1., .32 + 2.5 * np.linalg.norm(delta) / height)
    return previous + alpha * delta
