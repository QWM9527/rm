import sys
from pathlib import Path
import numpy as np
import cv2 as cv
from armor import panels

templates = []
for path in sys.argv[1:]:
    boxes = sorted((p for p in panels(cv.imread(path), 'red') if p[0][3]>150), key=lambda item:item[0][1])
    print([box for box, _ in boxes])
    assert len(boxes)==2
    templates.extend(feat for _,feat in boxes)
assert len(templates)==4
np.save(Path(__file__).with_name('templates.npy'), templates)
