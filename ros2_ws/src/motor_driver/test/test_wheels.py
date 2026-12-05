import pytest

from motor_driver.kinematics import StartKick, duty_range, fraction_to_duty, twist_to_wheels


def test_straight_and_turn():
    assert twist_to_wheels(0.15, 0.0, 0.16, 0.3) == (0.5, 0.5)
    left, right = twist_to_wheels(0.0, 1.0, 0.16, 0.3)
    assert left < 0 < right and abs(left + right) < 1e-9


def test_saturation_preserves_curvature():
    left, right = twist_to_wheels(0.3, 2.0, 0.16, 0.3)
    assert right == 1.0
    raw_l, raw_r = 0.3 - 2.0 * 0.08, 0.3 + 2.0 * 0.08
    assert abs(left / right - raw_l / raw_r) < 1e-9


def test_duty_mapping():
    assert fraction_to_duty(0.01, 40, 100, 0.02) == 0.0
    assert fraction_to_duty(-1.0, 40, 100, 0.02) == 100.0
    assert fraction_to_duty(0.5, 40, 100, 0.02) == 70.0


def test_duty_range_presets_and_override():
    presets = {'hard_floor': 60.0, 'carpet': 80.0}
    assert duty_range('hard_floor', presets, -1, 100) == (60.0, 100.0)
    assert duty_range('carpet', presets, -1, 100) == (80.0, 100.0)
    assert duty_range('carpet', presets, 70, 90) == (70.0, 90.0)


def test_duty_range_rejects_bad_values():
    presets = {'hard_floor': 60.0, 'carpet': 80.0}
    for args in (('grass', presets, -1, 100), ('carpet', presets, -1, 70),
                 ('hard_floor', presets, 120, 100), ('hard_floor', presets, -1, 0)):
        with pytest.raises(ValueError):
            duty_range(*args)


def test_start_kick_only_on_start_and_reverse():
    kick = StartKick()
    assert kick.apply(65.0, 0.1, 0.00, 90.0, 0.2) == 90.0   # starting from rest
    assert kick.apply(65.0, 0.1, 0.10, 90.0, 0.2) == 90.0   # still inside the kick
    assert kick.apply(65.0, 0.1, 0.25, 90.0, 0.2) == 65.0   # kick over
    assert kick.apply(65.0, -0.1, 0.30, 90.0, 0.2) == 90.0  # reversing kicks again
    assert kick.apply(0.0, 0.0, 0.35, 90.0, 0.2) == 0.0     # stop
    assert kick.apply(95.0, 0.9, 0.40, 90.0, 0.2) == 95.0   # never lowers the duty


def test_start_kick_disabled():
    assert StartKick().apply(65.0, 0.1, 0.0, 90.0, 0.0) == 65.0


def test_duty_slew_softens_starts_but_never_delays_stops():
    from motor_driver.kinematics import DutySlew
    slew = DutySlew()
    assert slew.apply(60.0, 0.1, 0.00, 200.0) == 0.0             # first tick starts from rest
    assert abs(slew.apply(60.0, 0.1, 0.05, 200.0) - 10.0) < 1e-9  # rises 200 %/s
    assert abs(slew.apply(60.0, 0.1, 0.10, 200.0) - 20.0) < 1e-9
    assert slew.apply(0.0, 0.0, 0.15, 200.0) == 0.0               # stop is immediate
    assert slew.apply(60.0, -0.1, 0.20, 200.0) == 0.0             # reversing restarts from rest
    assert DutySlew().apply(60.0, 0.1, 0.0, 0.0) == 60.0          # 0 disables the limit


def test_turning_on_the_spot_gets_more_power():
    from motor_driver.kinematics import command_min_duty, is_spin
    assert is_spin(-0.2, 0.2) and not is_spin(0.2, 0.4) and not is_spin(0.0, 0.3)
    assert command_min_duty(-0.2, 0.2, 50.0, 80.0, 100.0) == 80.0    # spin
    assert command_min_duty(0.2, 0.4, 50.0, 80.0, 100.0) == 50.0     # curve
    assert command_min_duty(-0.2, 0.2, 50.0, 80.0, 70.0) == 70.0     # never above max
    assert command_min_duty(-0.2, 0.2, 60.0, 40.0, 100.0) == 60.0    # never below min


def test_stall_boost_raises_min_duty_but_not_past_max():
    from motor_driver.kinematics import boosted_min_duty
    assert boosted_min_duty(25.0, 0.0, 70.0) == 25.0
    assert boosted_min_duty(25.0, 20.0, 70.0) == 45.0
    assert boosted_min_duty(65.0, 20.0, 70.0) == 70.0      # a spin preset near the cap
    assert boosted_min_duty(25.0, -5.0, 70.0) == 25.0      # never lowers the power


def test_start_kick_restarts_on_request():
    kick = StartKick()
    assert kick.apply(30.0, 0.5, 0.0, 60.0, 0.2) == 60.0   # starting: kick
    assert kick.apply(30.0, 0.5, 1.0, 60.0, 0.2) == 30.0   # cruising: no kick
    kick.restart()                                         # stalled: kick again
    assert kick.apply(30.0, 0.5, 1.1, 60.0, 0.2) == 60.0
    assert kick.apply(30.0, 0.5, 1.4, 60.0, 0.2) == 30.0
