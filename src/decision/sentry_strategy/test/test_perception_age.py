from types import SimpleNamespace
from rclpy.time import Time
from rclpy.clock import ClockType
from sentry_interfaces.msg import PerceptionContact, PerceptionContacts
from sentry_strategy.node import StrategyAdapter
from sentry_strategy.logic import evaluate, MatchSnapshot


def test_transport_time_is_added_to_contact_age():
    msg = PerceptionContacts()
    msg.header.stamp = Time(seconds=10).to_msg()
    msg.source_version = 1
    msg.valid = msg.coverage_complete = True
    for _ in range(2):
        contact = PerceptionContact()
        contact.classification = PerceptionContact.CLASS_ENEMY
        contact.confidence = .9
        contact.age_s = .4
        msg.contacts.append(contact)
    fake = SimpleNamespace(_contacts=msg, _contacts_at=object(), _fresh=lambda stamp: True,
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=10.4,clock_type=ClockType.ROS_TIME)))
    snapshot = StrategyAdapter._perception_snapshot(fake)
    assert all(c.age_s > .79 for c in snapshot.contacts)
    result = evaluate(MatchSnapshot(valid=True, match_active=True, alive=True, phase='EARLY'), snapshot)
    assert result.local_enemy_count == 0


def test_negative_contact_age_is_not_repaired_by_transit_time():
    msg = PerceptionContacts();msg.header.stamp=Time(seconds=10).to_msg()
    msg.source_version=1;msg.valid=msg.coverage_complete=True
    c=PerceptionContact();c.classification=c.CLASS_ENEMY;c.confidence=.9;c.age_s=-.1;msg.contacts.append(c)
    fake=SimpleNamespace(_contacts=msg,_contacts_at=object(),_fresh=lambda stamp:True,
        get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=10.4,clock_type=ClockType.ROS_TIME)))
    assert StrategyAdapter._perception_snapshot(fake).contacts[0].age_s < 0
