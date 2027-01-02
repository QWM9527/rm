from time import monotonic
from multi import MultiTracker, draw
import cv2 as cv

def main():
    title = 'RoboMaster | Camera 0 | P forecast | ESC to exit'
    camera = cv.VideoCapture(0, cv.CAP_V4L2)
    try:
        camera.set(3,1280)
        camera.set(4,720)
        tracker = MultiTracker(fps=camera.get(5) or 30)
        cv.namedWindow(title,cv.WINDOW_NORMAL)
        cv.resizeWindow(title,960,540)
        first = True
        predict_ms = 100
        last, fps = monotonic(), 0.
        while True:
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError('Camera read failed')
            row = tracker.update(frame)
            now = monotonic()
            rate = 1 / max(now-last, 1e-6)
            fps = rate if first else .9*fps + .1*rate
            last = now
            draw(frame, row, fps, predict_ms=predict_ms)
            cv.imshow(title,frame)
            key = cv.waitKey(1)
            if key in (ord('p'), ord('P')):
                predict_ms = 0 if predict_ms else 100
            if key in (27,113) or cv.getWindowProperty(title,cv.WND_PROP_VISIBLE)<1:
                break
            if first:
                print('Preview active',frame.shape,flush=True)
                first=False
    finally:
        camera.release()
        cv.destroyAllWindows()

if __name__ == '__main__':
    main()
