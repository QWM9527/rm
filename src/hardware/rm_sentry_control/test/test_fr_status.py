from rm_sentry_control.fr_status import fr_ready

OK = ('state=LOCALIZED candidate_acceptable=false localization_ready=true tf_active=true '
      'tracking_enabled=true tracking_failures=0 reason=ACCEPTED map_frame=map')


def test_fr_gate():
    assert fr_ready(OK, 0.1)
    for age in (-1, 0.5, float('nan')):
        assert not fr_ready(OK, age)
    for bad in ('', OK + ' state=LOCALIZED', OK.replace('map_frame=map', ''),
                OK.replace('LOCALIZED', 'TRACKING_HOLD'), OK.replace('LOCALIZED', 'DEGRADED'),
                OK.replace('failures=0', 'failures=1'), OK.replace('true', 'false')):
        assert not fr_ready(bad, 0.1)
