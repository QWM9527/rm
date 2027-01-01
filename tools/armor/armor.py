"""Image-space LED panel recognition and single target tracking."""
import geometry as geo
import argparse
import csv
from pathlib import Path
import cv2 as cv
import numpy as np

cv.setNumThreads(1)
LABELS = ('1', '3', 'base', 'outpost')


def feature(patch):
    a = cv.resize(patch, (32, 32), interpolation=cv.INTER_AREA)
    a = cv.GaussianBlur(a, (5, 5), 1.2)[6:26, 6:26].astype(np.float32)
    a -= a.mean()
    return a / max(1., np.linalg.norm(a))


def panels(frame, color, geometry=False, with_contour=False):
    b, g, r = cv.split(frame)
    if color == 'blue':
        b, r = r, b
    mask = cv.inRange(cv.subtract(r, cv.max(b, g)), 55, 255)
    mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    for contour in cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_NONE if with_contour else cv.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv.boundingRect(contour)
        if h < 12 or not .45 <= w/h <= 1.6 or cv.contourArea(contour) < .36*w*h:
            continue
        patch = r[y:y+h, x:x+w]
        a = cv.resize(patch, (24, 24), interpolation=cv.INTER_AREA)
        edges = [a[:5].max(0), a[-5:].max(0), a[:, :5].max(1), a[:, -5:].max(1)]
        if sum(e.mean() > 145 for e in edges) >= 2:
            item = (np.array([x+w/2, y+h/2, w, h]), feature(patch))
            if geometry:
                q = geo.corners(contour)
                corrected = feature(geo.rectify(r, q)) if q is not None else None
                yield (*item, q, corrected, contour) if with_contour else (*item, q, corrected)
            else:
                yield item


def classify(templates, feat, corrected):
    scores = (templates * feat).sum((1, 2))
    if corrected is not None:
        warped = (templates * corrected).sum((1, 2))
        if warped.max() > scores.max() + .05:
            scores = warped
    i = scores.argmax()
    score = float(scores[i])
    label = LABELS[i] if score > .34 and score - sorted(scores)[-2] > .065 else None
    return label, score


class Tracker:
    def __init__(self, color='red', target=None, fps=60):
        self.templates = np.load(Path(__file__).with_name('templates.npy'))
        self.color, self.target = color, target
        self.limit = max(1, round(.12*fps))
        self.quad = self.raw_center = self.center = None
        self.box = None
        self.hits = self.misses = 0
        self.label = None

    def update(self, frame):
        choices = []
        for box, feat, q, corrected, contour in panels(frame, self.color, geometry=True, with_contour=True):
            label, score = classify(self.templates, feat, corrected)
            quality = score - .25*abs(box[2]/box[3]-1.1)
            if self.box is None:
                if not label or self.target and self.target != label:
                    continue
            else:
                dx, dy, _, _ = (box-self.box)/self.box[3]
                if abs(dx)>3.9 or abs(dy)>.85 or not .55<box[3]/self.box[3]<1.7:
                    continue
                if label != self.label and score > .54:
                    continue
                quality -= .085*abs(dx)+.3*abs(dy)
            choices.append((quality, box, label, score, q, contour))
        if choices:
            _, self.box, observed, score, q, contour = max(choices, key=lambda c:c[0])
            self.raw_center = (geo.intersection(q) if q is not None
                               else self.box[:2].copy())
            self.quad = geo.stabilize(self.quad, geo.refine_panel(q, contour, frame, self.color), self.box[3])
            self.center = (geo.intersection(self.quad) if self.quad is not None
                           else geo.smooth(self.center, self.raw_center, self.box[3]))
            self.label = self.label or observed
            self.hits += 1
            self.misses = 0
            return ('locked' if self.hits >= 3 else 'candidate', self.label, observed, score, *self.box)
        self.quad = self.raw_center = self.center = None
        self.misses += 1
        if self.misses > self.limit or self.hits < 3:
            self.box = self.label = None
            self.hits = 0
        return ('lost' if self.box is None else 'missing', self.label, None, 0, None, None, None, None)


def main():
    from overlay import draw
    p = argparse.ArgumentParser()
    p.add_argument('video')
    p.add_argument('--color', choices=['red','blue'], default='red')
    p.add_argument('--target', choices=LABELS)
    p.add_argument('--output', default='track')
    args = p.parse_args()
    cap = cv.VideoCapture(int(args.video) if args.video.isdecimal() else args.video)
    if not cap.isOpened():
        raise ValueError(args.video)
    fps = cap.get(5) or 60
    tracker = Tracker(args.color, args.target, fps)
    out = cv.VideoWriter(args.output+'.mp4', cv.VideoWriter_fourcc(*'mp4v'), fps,
                         (int(cap.get(3)),int(cap.get(4))))
    if not out.isOpened():
        raise RuntimeError('VideoWriter failed')
    with open(args.output+'.csv','w') as f:
        writer = csv.writer(f)
        writer.writerow('frame state track observed similarity x y w h mode raw_x raw_y filtered_x filtered_y'.split())
        n = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            row = tracker.update(frame)
            mode = 'quad' if tracker.quad is not None else 'box'
            extra = [mode, *tracker.raw_center, *tracker.center] if tracker.center is not None else [None]*5
            writer.writerow([n,*row,*extra])
            draw(frame, tracker, row, fps)
            out.write(frame)
            n += 1
    out.release()
    cap.release()


if __name__ == '__main__':
    main()
