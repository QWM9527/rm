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
