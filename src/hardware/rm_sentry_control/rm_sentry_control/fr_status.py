"""Require a recent FR heartbeat in addition to the navigation TF check."""


def fr_ready(message, age):
    if not 0 <= age < 0.5:
        return False
    fields = {}
    for token in message.split():
        key, sep, value = token.partition('=')
        if not sep or key in fields:
            return False
        fields[key] = value
    expected = dict(state='LOCALIZED', localization_ready='true', tf_active='true',
                    tracking_enabled='true', map_frame='map', tracking_failures='0')
    return all(fields.get(k) == v for k, v in expected.items())
