import cv2 as cv
import numpy as np


def draw(frame, tracker, row, fps):
    state, label, obs, score, x, y, w, h = row
    mode = '---'
    if x is not None:
        mode = 'QUAD' if tracker.quad is not None else 'BOX'
        points = tracker.quad if mode == 'QUAD' else np.array([
            [x-w/2,y-h/2], [x+w/2,y-h/2], [x+w/2,y+h/2], [x-w/2,y+h/2]])
        draw_border(frame, points, (0,255,0) if mode == 'QUAD' else (0,150,255))
        center = tuple(np.rint(tracker.center).astype(int))
        cv.circle(frame, center, 5, (0,0,0), -1)
        cv.circle(frame, center, 3, (255,255,0), -1)
        cv.circle(frame, tuple(np.rint(tracker.raw_center).astype(int)), 1, (255,255,255), -1)
        cv.putText(frame, str(tuple(map(int,center))), (max(0,int(x-w/2)-5),max(68,int(y-h/2)-9)),
                   0,.6,(255,255,0),2,cv.LINE_AA)
    msg = (f'{tracker.color.upper()} {state} ID {label or "-"} Read {obs or "-"}'
           f'  {mode}  NCC {score:.2f}  {fps:.1f} FPS')
    cv.rectangle(frame,(0,0),(780,45),(20,20,20),-1)
    cv.putText(frame,msg,(12,30),0,.7,(70,255,180),2,cv.LINE_AA)

def draw_border(frame, points, ink):
    # Fixed-point coordinates retain 1/16 pixel motion across rasterization.
    q = np.rint(points * 16).astype(np.int32)
    cv.polylines(frame, [q], True, ink, 2, cv.LINE_AA, 4)
    for i in (0, 1):
        cv.line(frame, q[i], q[i+2], (0,255,255), 1, cv.LINE_AA, 4)
