from armor import Tracker, panels, cv
from collections import Counter
from time import monotonic
import csv

def main():
    cap = cv.VideoCapture(0)
    try:
        cap.set(3,1280)
        cap.set(4,720)
        tracker = Tracker('red','1',cap.get(5) or 30)
        states = Counter()
        start = monotonic()
        streak = longest = candidates = 0
        xs = []
        with open('live.csv','w') as f:
            w = csv.writer(f)
            w.writerow('seconds state track observed similarity x y width height'.split())
            while monotonic()-start < 15:
                ok, frame = cap.read()
                if not ok:
                    raise RuntimeError('Camera read failed')
                row = tracker.update(frame)
                w.writerow([monotonic()-start,*row])
                states[row[0]] += 1
                candidates += int(any(True for _ in panels(frame,'red')))
                streak = streak+1 if row[0]=='locked' else 0
                longest = max(longest,streak)
                if streak:
                    xs.append(row[4])
        print(frame.shape,states, 'fps',sum(states.values())/(monotonic()-start),'longest',longest,'panel frames',candidates,'x',min(xs,default=None),max(xs,default=None))
    finally:
        cap.release()

if __name__ == '__main__':
    main()
