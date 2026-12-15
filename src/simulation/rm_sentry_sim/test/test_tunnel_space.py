import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from tunnel_space import check_swept_box

def check(points,height=.25):
    return check_swept_box(points,[0,0],[1,0],.6,.6,height)

def test_empty_not_clear():
    assert check([])['status']=='unknown' and not check([])['clear']

def test_roof_rejects_passage():
    assert check([[.5,0,.24]])['status']=='blocked'

def test_side_obstacle_rejected():
    assert check([[.5,.32,.2]])['status']=='blocked'

def test_unfold_obstacle_not_fold_obstacle():
    assert check([[.5,0,.4]])['status']=='unknown'
    assert check([[.5,0,.4]],.65)['status']=='blocked'

def test_far_points_and_floor_not_collision():
    assert check([[.5,0,0],[3,0,.2]])['status']=='unknown'

def test_rotated_path():
    assert check_swept_box([[0,.5,.2]],[0,0],[0,1],.6,.6,.25)['status']=='blocked'

def test_invalid_envelope():
    with pytest.raises(ValueError):check_swept_box([], [0,0],[1,0],-1,.6,.25)
