import json

import pytest

from claude_ros import intent


def test_normalise_clamps_and_survives_garbage():
    d = intent.normalise({'linear': 3, 'angular': 'x', 'duration_s': 99, 'reason': 1}, 1.0, 6.0)
    assert d == {'linear': 1.0, 'angular': 0.0, 'turn_deg': 0.0, 'distance_m': 0.0,
                 'head_deg': 0.0, 'travel_m': 0.0,
                 'duration_s': 6.0, 'stop_distance_m': 0.0, 'reason': '1'}
    d = intent.normalise({'linear': float('nan'), 'angular': -2}, 1.0, 6.0)
    assert d['linear'] == 0.0 and d['angular'] == -1.0 and d['duration_s'] == 1.0


def test_round_trip():
    msg = intent.encode({'linear': 0.5, 'angular': -0.2, 'duration_s': 3.0, 'reason': 'ok'})
    assert intent.decode(msg)['angular'] == -0.2


def test_decode_rejects_non_objects():
    with pytest.raises(ValueError):
        intent.decode('[1, 2]')
    with pytest.raises(json.JSONDecodeError):
        intent.decode('not json')


def test_schema_is_strict():
    s = intent.DECISION_SCHEMA
    assert s['additionalProperties'] is False
    assert set(s['required']) == set(s['properties'])


def test_extras_trim_and_default():
    assert intent.extras({'say': '  hello\n there ', 'note': None}) == ('hello there', '')
    assert intent.extras({}) == ('', '')


def test_fixed_turn_is_in_place_with_a_signed_rate():
    d = intent.normalise({'linear': 0.8, 'angular': 0.0, 'turn_deg': -90}, 1.0, 6.0)
    assert d['linear'] == 0.0 and d['turn_deg'] == -90.0
    assert d['angular'] == -intent.TURN_RATE_DEFAULT
    d = intent.normalise({'angular': -0.1, 'turn_deg': 45}, 1.0, 6.0)
    assert d['angular'] == intent.TURN_RATE_MIN          # too slow to turn on carpet
    d = intent.normalise({'angular': 0.9, 'turn_deg': 720}, 1.0, 6.0)
    assert d['turn_deg'] == 180.0 and d['angular'] == 0.9


def test_no_fixed_turn_leaves_motion_alone():
    d = intent.normalise({'linear': 0.4, 'angular': 0.3, 'turn_deg': 0}, 1.0, 6.0)
    assert (d['linear'], d['angular'], d['turn_deg']) == (0.4, 0.3, 0.0)
    assert intent.decode('{"linear": 0.4}')['turn_deg'] == 0.0    # older senders still work


def test_fixed_distance_is_straight_with_a_signed_pace():
    d = intent.normalise({'linear': 0.0, 'angular': 0.7, 'distance_m': 1.2}, 1.0, 6.0)
    assert (d['linear'], d['angular'], d['distance_m']) == (intent.DRIVE_PACE_DEFAULT, 0.0, 1.2)
    d = intent.normalise({'linear': 0.05, 'distance_m': -0.5}, 1.0, 6.0)
    assert d['linear'] == -intent.DRIVE_PACE_MIN and d['distance_m'] == -0.5
    d = intent.normalise({'linear': 1.0, 'distance_m': 9.0}, 1.0, 6.0)
    assert d['distance_m'] == intent.MAX_DRIVE_M
    assert intent.normalise({'distance_m': -9.0}, 1.0, 6.0)['distance_m'] == -intent.MAX_REVERSE_M
    assert intent.normalise({'linear': 0.3, 'distance_m': 0.01}, 1.0, 6.0)['distance_m'] == 0.0


def test_fixed_turn_wins_over_distance():
    d = intent.normalise({'turn_deg': 90, 'distance_m': 1.0}, 1.0, 6.0)
    assert d['distance_m'] == 0.0 and d['linear'] == 0.0 and d['turn_deg'] == 90.0


def test_stop_distance_is_claudes_choice_within_safe_bounds():
    assert intent.normalise({'stop_distance_m': 0.25}, 1.0, 6.0)['stop_distance_m'] == 0.25
    assert intent.normalise({'stop_distance_m': 0.01}, 1.0, 6.0)['stop_distance_m'] == \
        intent.STOP_DISTANCE_MIN
    assert intent.normalise({'stop_distance_m': 5}, 1.0, 6.0)['stop_distance_m'] == \
        intent.STOP_DISTANCE_MAX
    for unset in ({}, {'stop_distance_m': 0}, {'stop_distance_m': 'x'}):
        assert intent.normalise(unset, 1.0, 6.0)['stop_distance_m'] == 0.0   # default


def test_open_ended_motion_is_held_until_the_next_decision():
    cruise = intent.normalise({'linear': 0.3, 'duration_s': 2.0}, 1.0, 6.0)
    assert intent.hold_until_next(cruise, 3.5, 6.0)['duration_s'] == 4.5
    assert intent.hold_until_next(cruise, 9.0, 6.0)['duration_s'] == 6.0     # capped
    long_hold = dict(cruise, duration_s=5.5)
    assert intent.hold_until_next(long_hold, 3.5, 6.0)['duration_s'] == 5.5  # never shortened
    for other in (intent.stop_intent('x'),
                  intent.normalise({'turn_deg': 90, 'duration_s': 1.0}, 1.0, 6.0),
                  intent.normalise({'distance_m': 0.5, 'duration_s': 1.0}, 1.0, 6.0)):
        assert intent.hold_until_next(other, 3.5, 6.0) == other


def test_waypoint_wins_and_is_clamped():
    d = intent.normalise({'linear': 0.0, 'turn_deg': 90, 'distance_m': 1.0,
                          'head_deg': 400, 'travel_m': 5.0}, 1.0, 6.0)
    assert d['travel_m'] == intent.MAX_TRAVEL_M and d['head_deg'] == 180.0
    assert d['turn_deg'] == 0.0 and d['distance_m'] == 0.0
    assert d['linear'] == intent.WAYPOINT_PACE_DEFAULT and d['angular'] == 0.0
    d = intent.normalise({'head_deg': 30, 'travel_m': 0.005}, 1.0, 6.0)
    assert d['travel_m'] == 0.0 and d['head_deg'] == 0.0      # too short: no waypoint
    d = intent.normalise({'head_deg': -20, 'travel_m': 0.8, 'linear': -0.5}, 1.0, 6.0)
    assert d['linear'] == 0.5                                  # always forward


def test_mission_status_defaults_to_working():
    assert intent.status_of({'mission_status': 'done'}) == 'done'
    assert intent.status_of({'mission_status': 'cannot'}) == 'cannot'
    assert intent.status_of({'mission_status': 'bogus'}) == 'working'
    assert intent.status_of(None) == 'working'


def test_mission_text_recognises_no_mission():
    assert intent.mission_text('  Find   the red ball ') == 'Find the red ball'
    for idle in ('', None, 'stop', 'STOP!', 'none', 'wait'):
        assert intent.mission_text(idle) == ''
