"""Track individual visible LED panels. IDs do not identify whole vehicles."""
import argparse
import csv
from dataclasses import dataclass, field
from pathlib import Path

import cv2 as cv
import numpy as np
from scipy.optimize import linear_sum_assignment

import geometry as geo
from overlay import draw_border
from armor import panels, classify


@dataclass
class Detection:
    color: str
    label: str
    score: float
    box: np.ndarray
    quad: object = None
    contour: object = None


@dataclass
class Track:
    uid: int
    det: Detection
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))
    hits: int = 0
    missed: int = 0
    center: object = None
    raw: object = None
    quad: object = None

    history: list = field(default_factory=list)

    def forecast(self, fps, milliseconds=100):
        """Screen-space translation for the display overlay only."""
        if len(self.history) < 3 or self.missed or milliseconds <= 0:
            return None
        points = np.asarray(self.history[-max(3, round(.08*fps)):])
        steps = np.diff(points, axis=0)
        speed = np.mean(steps, axis=0)
        shift = speed * (fps * milliseconds / 1000)
        distance = np.linalg.norm(shift)
        # Hide noisy, stopped or reversing tracks.
        if (distance < max(3., .06*self.det.box[3]) or
                np.dot(steps[-1], speed) <= 0 or
                np.linalg.norm(steps[-1]) < .25*np.linalg.norm(speed)):
            return None
        return shift

    def accept(self, d, frame=None):
        if self.hits:
            step = (d.box[:2] - self.det.box[:2]) / (1 + self.missed)
            self.velocity = .65 * step + .35 * self.velocity
        self.raw = geo.intersection(d.quad) if d.quad is not None else d.box[:2].copy()
        fitted = geo.refine_panel(d.quad, d.contour, frame, d.color)
        self.quad = geo.stabilize(self.quad, fitted, d.box[3])
        self.center = (geo.intersection(self.quad) if self.quad is not None
                       else geo.smooth(self.center, self.raw, d.box[3]))
        if self.missed:
            self.history.clear()
        self.history.append(self.center.copy())
        self.history = self.history[-12:]
        self.det = d
        self.hits += 1
        self.missed = 0

    def cost(self, d):
        if (d.color, d.label) != (self.det.color, self.det.label):
            return 1e5
        box = self.det.box
        ratio = d.box[3] / box[3]
        predicted = box[:2] + self.velocity * (1 + self.missed)
        distance = np.linalg.norm(d.box[:2] - predicted) / box[3]
        if not .55 < ratio < 1.8 or distance > 1.35 + .35*self.missed:
            return 1e5
        return distance + abs(np.log(ratio))


class MultiTracker:
    def __init__(self, fps=30, color='both'):
        self.templates = np.load(Path(__file__).with_name('templates.npy'))
        self.colors = ('red','blue') if color == 'both' else (color,)
        self.limit = max(2, round(.15*fps))
        self.tracks = []
        self.next_id = 1

    def update(self, frame):
        detections = []
        for color in self.colors:
            for box, feat, quad, corrected, contour in panels(frame, color, geometry=True, with_contour=True):
                label, score = classify(self.templates, feat, corrected)
                if label and score >= .36:
                    detections.append(Detection(color, label, score, box, quad, contour))
        return self.associate(detections, frame)

    def associate(self, detections, frame=None):
        matched = {}
        if self.tracks and detections:
            cost = np.array([[t.cost(d) for d in detections] for t in self.tracks])
            rows, cols = linear_sum_assignment(cost)
            matched = {i:j for i,j in zip(rows,cols) if cost[i,j] < 1e5}
        for i,t in enumerate(self.tracks):
            if i in matched:
                t.accept(detections[matched[i]], frame)
            else:
                t.missed += 1
                t.raw = t.center = t.quad = None
        self.tracks = [t for t in self.tracks if not t.missed or
                       (t.hits >= 3 and t.missed <= self.limit)]
        for j,d in enumerate(detections):
            if j not in matched.values() and d.score >= .62:
                t = Track(self.next_id, d)
                self.next_id += 1
                t.accept(d, frame)
                self.tracks.append(t)
        return [t for t in self.tracks if not t.missed and t.hits >= 3]


def draw_prediction(frame, q, center, shift):
    future = q + shift
    ink = (60, 255, 130)
    for a,b in zip(future, np.roll(future, -1, axis=0)):
        count = max(2, round(np.linalg.norm(b-a)/9))
        for i in range(count):
            start = tuple(np.rint(a+(b-a)*i/count).astype(int))
            end = tuple(np.rint(a+(b-a)*(i+.58)/count).astype(int))
            cv.line(frame,start,end,(15,35,20),3,cv.LINE_AA)
            cv.line(frame,start,end,ink,1,cv.LINE_AA)
    cv.arrowedLine(frame,tuple(np.rint(center).astype(int)),
                   tuple(np.rint(center+shift).astype(int)),ink,1,cv.LINE_AA,
                   tipLength=min(.45,6/np.linalg.norm(shift)))


def draw(frame, tracks, fps, compare=False, predict_ms=100):
    for t in tracks:
        d = t.det
        x,y,w,h = d.box
        if compare and d.quad is not None:
            cv.polylines(frame,[np.rint(d.quad).astype(np.int32)],True,(255,0,255),1)
        q = t.quad if t.quad is not None else np.array([
            [x-w/2,y-h/2],[x+w/2,y-h/2],[x+w/2,y+h/2],[x-w/2,y+h/2]])
        ink = (70,110,255) if d.color == 'red' else (255,190,40)
        draw_border(frame, q, ink)
        shift = t.forecast(fps, predict_ms)
        if shift is not None:
            draw_prediction(frame, q, t.center, shift)
        center = tuple(np.rint(t.center).astype(int))
        cv.circle(frame,center,4,(0,0,0),-1)
        cv.circle(frame,center,3,(255,255,0),-1)
        msg = f'#{t.uid} {d.color[0].upper()}{d.label}'
        width = cv.getTextSize(msg,0,.48,1)[0][0]
        pos = (max(0,min(frame.shape[1]-width-3,int(x)-width//2)),
               max(18,min(frame.shape[0]-5,int(y-h/2)-8 if t.uid%2 else int(y+h/2)+19)))
        cv.putText(frame,msg,pos,0,.48,(0,0,0),4,cv.LINE_AA)
        cv.putText(frame,msg,pos,0,.48,ink,1,cv.LINE_AA)
    cv.rectangle(frame,(0,0),(580,36),(20,20,20),-1)
    if predict_ms:
        cv.putText(frame,f'-- Forecast +{predict_ms} ms',(310,25),0,.62,(60,255,130),2)
    cv.putText(frame,f'Panels: {len(tracks)}   {fps:.1f} FPS',(10,25),0,.66,(70,255,180),2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('video')
    parser.add_argument('--color',choices=['red','blue','both'],default='both')
    parser.add_argument('--output',default='multi')
    parser.add_argument('--compare', action='store_true', help='show original corners in magenta')
    parser.add_argument('--predict-ms', type=int, default=100)
    args = parser.parse_args()
    if not 0 <= args.predict_ms <= 500:
        parser.error('predict-ms must be between 0 and 500')
    cap = cv.VideoCapture(args.video)
    if not cap.isOpened():
        raise ValueError(args.video)
    fps = cap.get(5) or 30
    tracker = MultiTracker(fps,args.color)
    out = cv.VideoWriter(args.output+'.mp4',cv.VideoWriter_fourcc(*'mp4v'),fps,
                         (int(cap.get(3)),int(cap.get(4))))
    try:
        if not out.isOpened():
            raise RuntimeError('VideoWriter failed')
        with open(args.output+'.csv','w',newline='') as f:
            writer = csv.writer(f)
            writer.writerow('frame count id color label ncc mode raw_x raw_y x y'.split())
            n = 0
            while True:
                ok,frame = cap.read()
                if not ok:
                    break
                tracks = tracker.update(frame)
                if not tracks:
                    writer.writerow([n,0]+[None]*9)
                for t in tracks:
                    d = t.det
                    writer.writerow([n,len(tracks),t.uid,d.color,d.label,d.score,
                                     'quad' if d.quad is not None else 'box',*t.raw,*t.center])
                draw(frame,tracks,fps,args.compare,args.predict_ms)
                out.write(frame)
                n += 1
    finally:
        out.release()
        cap.release()


if __name__ == '__main__':
    main()
