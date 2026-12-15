import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from tunnel_geometry import detect

def scene(roof):
    return np.array([(x,y,z) for x in (.02,.12,.22,.32) for y in (.02,.12,.22,.32) for z in (0.,.001,roof,roof+.001)])

def test_low_roof_rejected():
    r=detect(scene(.25));assert len(r)==1 and r[0]['height_class']=='insufficient'
    assert not r[0]['passage_clear'] and not r[0]['unfold_clear']

def test_fold_candidate_is_not_permission():
    r=detect(scene(.31));assert r[0]['height_class']=='fold_required'
    assert not r[0]['passage_clear'] and not r[0]['unfold_clear']

def test_missing_floor_unknown():
    assert detect(scene(.31)[scene(.31)[:,2]>.1])==[]

def test_invalid_points_and_empty():
    assert detect(np.empty((0,3)))==[]
    assert detect([[float('nan'),0,0]])==[]

def test_small_obstacle_is_not_averaged_away():
    r=detect(np.vstack([scene(.31),[.02,.02,.15]]))
    assert not r or all(not c['passage_clear'] for c in r)

def test_square_does_not_guess_direction():
    assert detect(scene(.31))[0]['approach_proposal'] is None

def test_beam_proposes_both_sides_without_granting_clearance():
    points=[(x,y,z) for x in (.02,.12,.22) for y in np.arange(.02,1,.1) for z in (0.,.001,.31,.311)]
    c=detect(points)[0];p=c['approach_proposal']
    assert p is not None and abs(p['axis_xy'][0])>.99
    assert len(p['endpoints_xy'])==2 and not c['passage_clear']

def test_occluded_floor_uses_nearby_floor_support():
    roof=[(x,y,z) for x in (.02,.12,.22) for y in np.arange(.02,.80,.1) for z in (.25,.251)]
    floor=[(x,y,z) for x in (-.55,-.45) for y in np.arange(.02,.80,.1) for z in (0.,.001)]
    r=detect(roof+floor,min_observed_cells=6,min_observed_span_m=.1)
    assert len(r)==1 and r[0]['observed_cells']>=6
    assert r[0]['approach_proposal'] is not None
    assert r[0]['floor_support_distance_m']<=1.0
    assert not r[0]['passage_clear']
