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


def fit_edges(q, contour):
    """Intersect lines fitted to the middle of each border, excluding bevels."""
    if q is None or contour is None:
        return q
    points = contour.reshape(-1, 2).astype(np.float32)
    edges = np.roll(q, -1, axis=0) - q
    lengths = np.linalg.norm(edges, axis=1)
    scale = lengths.min()
    if scale < 32:
        return q
    normals, offsets = [], []
    for a, edge, length in zip(q, edges, lengths):
        u = edge / length
        delta = points - a
        along = delta @ u / length
        dist = abs(delta @ np.array([-u[1], u[0]]))
        keep = (along > .17) & (along < .83) & (dist < max(3, .11*scale))
        if keep.sum() < 6 or np.ptp(along[keep]) < .4:
            return q
        vx, vy, x, y = cv.fitLine(points[keep], cv.DIST_L2, 0, .01, .01).ravel()
        if abs(vx*u[0]+vy*u[1]) < .94:
            return q
        normals.append([-vy, vx])
        offsets.append(vx*y-vy*x)
    lines = np.column_stack((normals, -np.asarray(offsets)))
    cross = np.cross(np.roll(lines, 1, axis=0), lines)
    if np.min(abs(cross[:, 2])) < .45:
        return q
    fitted = cross[:, :2] / cross[:, 2:]
    if (not cv.isContourConvex(fitted) or
            np.linalg.norm(fitted-q, axis=1).max() > max(3, .16*scale)):
        return q
    return fitted


def stabilize(previous, q, height):
    """Filter translation and shape separately so motion need not drag the box."""
    if previous is None or q is None:
        return q
    # Polygon approximation can change its starting vertex near a diagonal.
    options = np.stack([np.roll(q, k, axis=0) for k in range(4)])
    q = options[np.sum((options-previous)**2, axis=(1,2)).argmin()]
    delta = q - previous
    shift = np.median(delta, axis=0)
    motion = np.linalg.norm(shift) / height
    # Ignore subpixel contour chatter, bounded against the last displayed quad.
    if np.max(np.linalg.norm(delta, axis=1)) < min(1.2, .05 * height):
        return previous
    if motion > .20:
        return q
    residual = delta - shift
    alpha = min(1., .18 + 7*max(0., motion-.012))
    shape = np.linalg.norm(residual, axis=1) / height
    weights = np.clip(.16 + 2.8*(shape-.04), .16, 1.)
    # Suppress a lone corner excursion while the other three agree.
    if (shape > .12).sum() == 1:
        weights[shape > .12] = .08
    result = (previous + alpha*shift + weights[:, None]*residual).astype(np.float32)
    return result if cv.isContourConvex(result) else q


def refine_border(q, channel):
    """Locate the outer rising LED edges in the original intensity channel."""
    if q is None or channel is None:
        return q
    edges = np.roll(q, -1, axis=0) - q
    lengths = np.linalg.norm(edges, axis=1)
    if lengths.min() < 9:
        return q
    tangent = edges / lengths[:, None]
    inward = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    # Sample only the central 60% of each edge, avoiding bevels and corners.
    along = np.linspace(-.3, .3, 13, dtype=np.float32)
    mid = q + .5 * edges
    base = mid[:, None] + along[None, :, None] * edges[:, None]
    dist = np.arange(-4, 4.25, .25, dtype=np.float32)
    xy = base[:, :, None] + inward[:, None, None] * dist[None, :, None]
    if (xy.min() < 0 or (xy >= np.array(channel.shape[::-1])-1).any()):
        return q
    profiles = cv.remap(channel, xy.reshape(-1, len(dist), 2).astype(np.float32),
                        None, cv.INTER_LINEAR).reshape(4, len(along), -1).astype(np.float32)
    # Gradient centroid across a 1.5 px baseline suppresses quantization noise.
    grad = np.maximum(profiles[:, :, 6:] - profiles[:, :, :-6] - 8, 0)
    weight = grad.sum(2)
    offsets = (grad @ dist[3:-3]) / np.maximum(weight, 1)
    good = (grad.max(2) > 22) & (abs(offsets - np.median(offsets, axis=1)[:, None]) < 1.6)
    count = good.sum(1)
    if count.min() < 8:
        return q
    intercept = (offsets * good).sum(1) / count
    centered = along - (along * good).sum(1)[:, None] / count[:, None]
    # Regularize edge rotation more strongly on short, poorly sampled sides.
    slope = (centered * offsets * good).sum(1) / ((centered**2 * good).sum(1) + .25)
    intercept -= slope * (along * good).sum(1) / count
    normals = inward - tangent * (slope / lengths)[:, None]
    lines = np.column_stack((normals, -(normals * mid).sum(1) - intercept))
    cross = np.cross(np.roll(lines, 1, axis=0), lines)
    if abs(cross[:, 2]).min() < .5:
        return q
    candidate = (cross[:, :2] / cross[:, 2:]).astype(np.float32)
    sides = np.roll(candidate, -1, axis=0) - candidate
    ratios = np.linalg.norm(sides, axis=1) / lengths
    if (not cv.isContourConvex(candidate) or np.max(abs(ratios-1)) > .3
            or np.linalg.norm(candidate-q, axis=1).max() > 4):
        return q
    return candidate


def refine_panel(q, contour, frame, color):
    fitted = fit_edges(q, contour)
    if fitted is None or frame is None:
        return fitted
    x, y = np.maximum(0, np.floor(fitted.min(0)).astype(int) - 6)
    right, bottom = np.ceil(fitted.max(0)).astype(int) + 7
    roi = frame[y:bottom, x:right, 2 if color == 'red' else 0]
    origin = np.float32([x, y])
    return refine_border(fitted - origin, roi) + origin
