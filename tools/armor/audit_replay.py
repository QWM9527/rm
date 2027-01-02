"""Read-only media timing and CSV completeness audit. No live tracker dependency."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import cv2 as cv
import numpy as np


def timing(pts, fps):
    if not np.isfinite(fps) or fps <= 0 or len(pts) < 2:
        raise ValueError("Need at least two frames and a valid nominal frame rate")
    delta = np.diff(pts)
    if not np.isfinite(delta).all() or not (delta > 0).any():
        raise ValueError("No usable presentation timestamps from decoder")
    period = 1000 / fps
    return dict(frames=len(pts), nominal_fps=fps,
                median_interval_ms=float(np.median(delta)),
                non_increasing=int((delta <= 0).sum()),
                short_intervals=int(((delta > 0) & (delta < period*.5)).sum()),
                long_intervals=int((delta > period*1.5).sum()),
                unusual_frame_indices=(np.flatnonzero((delta < period*.5) |
                                                       (delta > period*1.5))+1).tolist())


def coverage(rows, frames):
    counts = Counter()
    seen = set()
    for row in rows:
        key = int(row['frame']), int(row['id'])
        status = row['status']
        if key in seen or not 0 <= key[0] < frames or status not in ('matched','missing','end'):
            raise ValueError(f'Invalid or duplicate entry {key} ({status})')
        seen.add(key)
        counts[status] += 1
    eligible = counts['matched'] + counts['missing']
    return dict(rows=len(seen), matched=counts['matched'], missing=counts['missing'],
                end=counts['end'], matched_fraction=counts['matched']/eligible if eligible else None)


def audit(video, log):
    cap = cv.VideoCapture(str(video))
    pts = []
    try:
        if not cap.isOpened():
            raise ValueError('Cannot read video')
        fps = cap.get(cv.CAP_PROP_FPS)
        while cap.grab():
            pts.append(cap.get(cv.CAP_PROP_POS_MSEC))
    finally:
        cap.release()
    with log.open(newline='') as f:
        rows = csv.DictReader(f)
        if not {'frame','id','status'}.issubset(rows.fieldnames or []):
            raise ValueError('Expected frame, id, status columns')
        return dict(media=timing(pts, fps), log=coverage(rows,len(pts)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('video', type=Path)
    parser.add_argument('log', type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.video,args.log),indent=2))
