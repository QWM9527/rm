import pytest
from audit_replay import coverage, timing


def test_timestamp_quality():
    result = timing([0,10,10,12,35],100)
    assert result['unusual_frame_indices'] == [2,3,4]
    assert result['non_increasing'] == 1
    with pytest.raises(ValueError):
        timing([0,0,0],30)


def test_coverage():
    rows = [dict(frame=i, id=1, status=s) for i,s in enumerate(('matched','missing','end'))]
    assert coverage(rows,3)['matched_fraction'] == .5
    assert coverage(rows[2:],3)['matched_fraction'] is None
    with pytest.raises(ValueError):
        coverage(rows+rows,3)
