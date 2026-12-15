import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from tunnel_planner import plan_passage,select_passage

def candidate(center_y=3.45):
    return dict(bounds_xy=[-2.7,-2.6,center_y-.35,center_y+.35],
                approach_proposal=dict(axis_xy=[1.,0.],status='hypothesis'),
                min_observed_clearance=.24,height_class='insufficient',
                observed_cells=7,space_checks=None)

def test_plan_uses_separate_exit_standoff():
    p=plan_passage(candidate(),[-3.7,3.45],standoff=.8,exit_standoff=1.3)
    assert p['near_goal']==pytest.approx([-3.5,3.45])
    assert p['far_goal']==pytest.approx([-1.3,3.45])
    assert p['axis']==[1.,0.]

def test_selection_rejects_lateral_candidate():
    good=candidate()
    lateral=candidate(2.65)
    plan,rejected,diagnostics=select_passage(
        [lateral,good],[-3.7,3.45],[-3.6,3.4],allow_insufficient=True,
        approach_direction=[1.,0.],exit_standoff=1.3)
    assert plan is not None and plan['center']==pytest.approx([-2.65,3.45])
    assert any('lateral' in item['reason'] for item in rejected)
    assert len(diagnostics)==2
