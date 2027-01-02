"""Offline overlay consistency, measured against later same-track detections."""
import argparse
import csv
import cv2 as cv
import numpy as np
from multi import MultiTracker


def evaluate(video, output, milliseconds=100):
    cap = cv.VideoCapture(video)
    fps = cap.get(cv.CAP_PROP_FPS)
    if not cap.isOpened() or fps <= 0 or milliseconds <= 0:
        cap.release()
        raise ValueError("Expected a video with valid FPS and a positive horizon")
    lag = max(1, round(fps * milliseconds / 1000))
    tracker = MultiTracker(fps)
    pending = {}
    frame = total = issued = 0
    scores = []
    try:
        with open(output, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['frame','id','status','hold_px','forecast_px'])
            while True:
                ok, image = cap.read()
                if not ok:
                    break
                tracks = tracker.update(image)
                observed = {t.uid: t.raw for t in tracks}
                for uid, start, future in pending.pop(frame, []):
                    if uid not in observed:
                        writer.writerow([frame-lag,uid,'missing','',''])
                        continue
                    errors = [np.linalg.norm(p-observed[uid]) for p in (start,future)]
                    scores.append(errors)
                    writer.writerow([frame-lag,uid,'matched',*errors])
                for t in tracks:
                    total += 1
                    shift = t.forecast(fps, milliseconds)
                    if shift is not None:
                        issued += 1
                        pending.setdefault(frame+lag, []).append((t.uid,t.center,t.center+shift))
                frame += 1
            for end, items in pending.items():
                for uid, _, _ in items:
                    writer.writerow([end-lag,uid,'end','',''])
    finally:
        cap.release()
    print('frames, lag, observations, forecasts, matched:', frame,lag,total,issued,len(scores))
    if scores:
        a = np.asarray(scores)
        print('hold vs forecast (px), median and P90:', np.percentile(a,[50,90],axis=0))
        print('forecast closer:', np.mean(a[:,1] < a[:,0]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('video')
    parser.add_argument('--output',default='forecast_errors.csv')
    parser.add_argument('--ms',type=float,default=100)
    args = parser.parse_args()
    evaluate(args.video,args.output,args.ms)
