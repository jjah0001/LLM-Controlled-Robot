import math

from claude_ros import control as c

LIM = c.ControlLimits()
CLEAR = c.Perception(front=None, rear=None, front_known=True, rear_known=True)


def _run(intent, perception, seconds, state=None, dt=0.05, t0=0.0):
    state = state or c.ControllerState()
    t = t0
    trace = []
    while t < t0 + seconds:
        t += dt
        state = c.step(state, intent, perception, LIM, t, dt)
        trace.append(state)
    return state, trace


def test_ramps_smoothly_to_target():
    intent = c.Intent(linear=1.0, expires_at=100.0)
    state, trace = _run(intent, CLEAR, 2.0)
    assert abs(state.linear - LIM.max_linear) < 1e-9
    steps = [b.linear - a.linear for a, b in zip(trace, trace[1:])]
    assert max(steps) <= LIM.accel_linear * 0.05 + 1e-9   # never jumps


def test_expired_intent_decays_to_zero():
    intent = c.Intent(linear=1.0, expires_at=1.0)
    state, _ = _run(intent, CLEAR, 2.0)
    assert state.linear == 0.0
    assert 'intent_expired' in state.flags


def test_slows_then_stops_near_obstacle():
    intent = c.Intent(linear=1.0, expires_at=100.0)
    slow = c.Perception(front=0.45, front_known=True)
    state, _ = _run(intent, slow, 3.0)
    assert 0.0 < state.linear < LIM.max_linear
    blocked = c.Perception(front=0.15, front_known=True)
    state, _ = _run(intent, blocked, 3.0, state=state)
    assert state.linear == 0.0
    assert 'blocked_front' in state.flags


def test_hard_stop_bypasses_ramp():
    moving = c.ControllerState(linear=LIM.max_linear)
    intent = c.Intent(linear=1.0, expires_at=100.0)
    state = c.step(moving, intent, c.Perception(front=0.05, front_known=True), LIM, 1.0, 0.05)
    assert state.linear == 0.0
    assert 'emergency_stop_front' in state.flags


def test_can_turn_in_place_when_blocked():
    intent = c.Intent(linear=0.0, angular=1.0, expires_at=100.0)
    state, _ = _run(intent, c.Perception(front=0.1, front_known=True), 2.0)
    assert state.linear == 0.0
    assert abs(state.angular - LIM.max_turn_while_blocked) < 1e-9


def test_no_forward_motion_without_sensors():
    intent = c.Intent(linear=1.0, expires_at=100.0)
    state, _ = _run(intent, c.Perception(), 1.0)
    assert state.linear == 0.0
    assert 'no_forward_sensor' in state.flags


def test_steers_away_from_close_right_wall():
    intent = c.Intent(linear=1.0, expires_at=100.0)
    p = c.Perception(front=None, side_right=0.03, front_known=True)
    state, _ = _run(intent, p, 2.0)
    assert state.angular > 0.0


def test_cliff_ahead_stops_at_once_but_allows_turning_and_reversing():
    moving = c.ControllerState(linear=LIM.max_linear)
    edge = c.Perception(front_known=True, rear_known=True, cliff_front=True)
    state = c.step(moving, c.Intent(linear=1.0, expires_at=100.0), edge, LIM, 1.0, 0.05)
    assert state.linear == 0.0
    assert 'emergency_stop_cliff_front' in state.flags and 'cliff_front' in state.flags
    state, _ = _run(c.Intent(angular=1.0, expires_at=100.0), edge, 2.0)
    assert state.linear == 0.0 and abs(state.angular - LIM.max_turn_while_blocked) < 1e-9
    state, _ = _run(c.Intent(linear=-1.0, expires_at=100.0), edge, 2.0)
    assert state.linear < 0.0


def test_cliff_behind_blocks_reversing():
    edge = c.Perception(front_known=True, rear_known=True, cliff_rear=True)
    state, _ = _run(c.Intent(linear=-1.0, expires_at=100.0), edge, 1.0)
    assert state.linear == 0.0 and 'cliff_rear' in state.flags


def test_silent_cliff_sensors_block_travel():
    blind = c.Perception(front_known=True, rear_known=True, cliff_known=False)
    for linear in (1.0, -1.0):
        state, _ = _run(c.Intent(linear=linear, expires_at=100.0), blind, 1.0)
        assert state.linear == 0.0 and 'no_cliff_sensor' in state.flags


def test_fixed_turn_stops_at_the_angle():
    for degrees, rate in ((90.0, 0.5), (-45.0, 0.5), (180.0, 1.0), (10.0, 0.3)):
        turn = math.radians(degrees)
        intent = c.Intent(linear=0.0, angular=math.copysign(rate, turn), turn=turn,
                          expires_at=100.0)
        state, trace = _run(intent, CLEAR, 8.0)
        assert state.angular == 0.0 and state.linear == 0.0
        assert 'turn_complete' in state.flags
        assert abs(state.turned - turn) <= LIM.turn_tolerance + math.radians(1.0)
        assert all(abs(s.angular) <= rate * LIM.max_angular + 1e-9 for s in trace)


def test_fixed_turn_ignores_linear_and_stops_when_it_expires():
    intent = c.Intent(linear=1.0, angular=0.5, turn=math.radians(360.0), expires_at=2.0)
    state, trace = _run(intent, CLEAR, 4.0)
    assert all(s.linear == 0.0 for s in trace)
    assert state.angular == 0.0 and 'intent_expired' in state.flags


def test_fixed_turn_continues_from_the_angle_already_turned():
    turn = math.radians(90.0)
    intent = c.Intent(angular=0.5, turn=turn, expires_at=100.0)
    half = c.ControllerState(turned=turn - math.radians(1.0))
    state = c.step(half, intent, CLEAR, LIM, 1.0, 0.05)
    assert state.angular == 0.0 and 'turn_complete' in state.flags


def test_fixed_distance_stops_at_the_distance_without_overshoot():
    for metres, pace in ((1.0, 0.6), (0.3, 1.0), (-0.4, -0.4), (0.05, 0.4)):
        intent = c.Intent(linear=pace, distance=metres, expires_at=100.0)
        state, trace = _run(intent, CLEAR, 15.0)
        assert 'drive_complete' in state.flags and state.linear == 0.0
        assert abs(state.driven - metres) <= LIM.drive_tolerance + 0.005
        assert abs(max((s.driven for s in trace), key=abs)) <= abs(metres) + 0.005


def test_fixed_distance_holds_its_heading():
    intent = c.Intent(linear=0.5, distance=1.0, expires_at=100.0)
    drifted = c.ControllerState(turned=math.radians(10.0))
    state = c.step(drifted, intent, CLEAR, LIM, 0.05, 0.05)
    assert state.angular < 0.0                      # drifted left, so steer right


def test_fixed_distance_still_obeys_the_safety_layer():
    intent = c.Intent(linear=0.5, distance=1.0, expires_at=100.0)
    state, _ = _run(intent, c.Perception(front=0.15, front_known=True), 2.0)
    assert state.linear == 0.0 and 'blocked_front' in state.flags
    state, _ = _run(intent, c.Perception(cliff_front=True, front_known=True), 2.0)
    assert state.linear == 0.0


def test_measured_overspeed_scales_the_command_down():
    # Commanded at the clearance cap, but the LiDAR sees the robot closing 3x faster.
    cap = c.clearance_speed_cap(0.5, LIM)
    moving = c.ControllerState(linear=cap)
    fast = c.Perception(front=0.5, front_known=True, front_closing=3.0 * cap)
    state = c.step(moving, c.Intent(linear=1.0, expires_at=100.0), fast, LIM, 1.0, 0.05)
    assert 'overspeed_front' in state.flags
    assert state.linear < cap


def test_emergency_stop_allows_for_the_real_speed():
    moving = c.ControllerState(linear=0.05)
    intent = c.Intent(linear=1.0, expires_at=100.0)
    # At the commanded 0.05 m/s, 0.3 m of clearance is plenty...
    slow = c.Perception(front=0.3, front_known=True, front_closing=0.05)
    assert 'emergency_stop_front' not in c.step(moving, intent, slow, LIM, 1.0, 0.05).flags
    # ...but not when the LiDAR measures the robot really closing at 0.6 m/s.
    fast = c.Perception(front=0.3, front_known=True, front_closing=0.6)
    state = c.step(moving, intent, fast, LIM, 1.0, 0.05)
    assert state.linear == 0.0 and 'emergency_stop_front' in state.flags


def test_stopping_distance_grows_with_speed():
    assert c.stopping_distance(0.0, LIM) == 0.0
    assert c.stopping_distance(0.5, LIM) > 2 * c.stopping_distance(0.25, LIM)


def test_intent_chooses_its_own_stop_distance():
    tight = c.Perception(front=0.22, front_known=True)
    default, _ = _run(c.Intent(linear=1.0, expires_at=100.0), tight, 2.0)
    assert default.linear == 0.0 and 'blocked_front' in default.flags   # 0.22 < 0.25 default
    doorway, _ = _run(c.Intent(linear=1.0, expires_at=100.0, stop_distance=0.15), tight, 2.0)
    assert doorway.linear > 0.0                                          # may creep on
    lim = c.limits_for(c.Intent(stop_distance=0.5), LIM)
    assert lim.stop_distance == 0.5
    assert abs(lim.slow_distance - lim.stop_distance
               - (LIM.slow_distance - LIM.stop_distance)) < 1e-9        # same slow-down span


def test_reversing_also_brakes_on_the_real_speed():
    backing = c.ControllerState(linear=-0.05)
    intent = c.Intent(linear=-1.0, expires_at=100.0)
    slow = c.Perception(rear=0.3, front_known=True, rear_known=True, rear_closing=0.05)
    assert 'emergency_stop_rear' not in c.step(backing, intent, slow, LIM, 1.0, 0.05).flags
    fast = c.Perception(rear=0.3, front_known=True, rear_known=True, rear_closing=0.6)
    state = c.step(backing, intent, fast, LIM, 1.0, 0.05)
    assert state.linear == 0.0 and 'emergency_stop_rear' in state.flags
    cap = c.clearance_speed_cap(0.5, LIM)
    over = c.Perception(rear=0.5, front_known=True, rear_known=True, rear_closing=3.0 * cap)
    state = c.step(c.ControllerState(linear=-cap), intent, over, LIM, 1.0, 0.05)
    assert 'overspeed_rear' in state.flags and -cap < state.linear <= 0.0


def test_never_reverses_without_a_rear_sensor():
    # The LiDAR is the only sensor behind: with it down, reversing is refused outright.
    blind = c.Perception(front=1.0, front_known=True, rear_known=False)
    state, _ = _run(c.Intent(linear=-0.3, expires_at=100.0), blind, 1.0)
    assert state.linear == 0.0 and 'no_rear_sensor' in state.flags
    # ...and if it drops out mid-reverse, the robot stops at once instead of ramping down.
    backing = c.ControllerState(linear=-0.1)
    state = c.step(backing, c.Intent(linear=-1.0, expires_at=100.0), blind, LIM, 1.0, 0.05)
    assert state.linear == 0.0 and 'emergency_stop_rear' in state.flags


def test_overspeed_holds_a_creep_instead_of_stalling():
    # Repeated overspeed ticks must not drive the command to zero (brake, then lurch):
    # it settles at a steady creep, and the stop distance still stops the robot.
    cap = c.clearance_speed_cap(0.6, LIM)
    fast = c.Perception(front=0.6, front_known=True, front_closing=4.0 * cap)
    state, trace = _run(c.Intent(linear=1.0, expires_at=100.0), fast, 3.0,
                        state=c.ControllerState(linear=cap))
    assert all(s.linear > 0.0 for s in trace)
    assert abs(state.linear - LIM.min_drive_speed) < 1e-9
    blocked = c.Perception(front=0.2, front_known=True, front_closing=4.0 * cap)
    state, _ = _run(c.Intent(linear=1.0, expires_at=100.0), blocked, 1.0, state=state)
    assert state.linear == 0.0


def _leg(head_deg, travel, linear=0.6):
    return c.Intent(linear=linear, head=math.radians(head_deg), travel=travel, expires_at=100.0)


def test_waypoint_rolls_and_steers_at_once_without_stopping():
    state, trace = _run(_leg(30, 1.0), CLEAR, 20.0)
    moving = [s for s in trace if 'waypoint_reached' not in s.flags]
    # From the first moments it rolls forward and curves left together: no spin, no stop.
    assert all(s.linear > 0.0 for s in moving[5:])
    assert trace[5].angular > 0.0 and trace[5].linear > 0.0
    assert abs(state.turned - math.radians(30)) < math.radians(3)
    assert abs(state.driven - 1.0) < 0.03 and state.linear == 0.0


def test_waypoint_behind_turns_in_place_then_rolls_before_lined_up():
    state, trace = _run(_leg(120, 0.5), CLEAR, 15.0)
    assert trace[3].linear == 0.0 and 'turning_to_waypoint' in trace[3].flags
    first_roll = next(s for s in trace if s.linear > 0.0)
    assert math.radians(60) < first_roll.turned < math.radians(120)
    assert abs(state.turned - math.radians(120)) < math.radians(4)


def test_a_new_waypoint_bends_the_path_without_stopping():
    state, first = _run(_leg(0, 1.0), CLEAR, 3.0)
    # The next decision arrives mid-leg; the node restarts turned/driven for the new leg.
    state = c.ControllerState(linear=state.linear, angular=state.angular)
    state, second = _run(_leg(-25, 1.0), CLEAR, 3.0, state=state, t0=3.0)
    assert all(s.linear > 0.0 for s in first[5:] + second)


def test_waypoint_still_obeys_the_safety_layer():
    state, _ = _run(_leg(0, 2.0), c.Perception(front=0.2, front_known=True, rear_known=True), 2.0)
    assert state.linear == 0.0 and 'blocked_front' in state.flags
