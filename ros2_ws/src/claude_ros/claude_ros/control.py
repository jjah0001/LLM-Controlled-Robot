"""Local motion control: turns Claude's slow, coarse intents into smooth, safe velocity.

Pure Python so the behaviour can be unit tested without ROS or hardware.

Pipeline each control tick (default 20 Hz):
  1. target   = latest intent (or zero once it has expired). A fixed turn (intent.turn) rotates
                in place, eases off as it nears the angle, and stops once it gets there. A fixed
                distance (intent.distance) drives straight, holding its heading, eases off as
                it nears the distance, and stops once it gets there
  2. limit    = slow down in proportion to the free space ahead/behind, stop inside stop_distance,
                and never travel toward an edge (drop) seen by the cliff sensors
  3. steer    = add a small bias away from walls that are close beside the robot
  4. ramp     = move the commanded velocity toward the target under acceleration limits
  5. e-stop   = bypass the ramp and zero forward/backward speed once the clearance is inside
                hard_stop_distance plus the distance needed to stop from the real speed, or as
                soon as a cliff sensor sees an edge in the direction of travel

The motors have no encoders and their PWM never drops below min_duty, so the real speed can be
several times the commanded one. Steps 2 and 5 therefore also use the approach speed measured
from the LiDAR (Perception.front_closing / rear_closing) whenever it is known, not only the
command, in both directions of travel.
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field


@dataclass
class ControlLimits:
    max_linear: float = 0.25          # m/s
    max_angular: float = 1.2          # rad/s
    accel_linear: float = 0.25        # m/s^2 when speeding up
    decel_linear: float = 0.8         # m/s^2 when slowing down
    accel_angular: float = 1.5        # rad/s^2
    stop_distance: float = 0.25       # m of clearance at which travel in that direction stops
    slow_distance: float = 0.90       # m of clearance at which slowing down begins
    hard_stop_distance: float = 0.10  # m of clearance that triggers an immediate stop
    reaction_time_s: float = 0.25     # s from an obstacle being scanned to the motors braking
    brake_decel: float = 1.0          # m/s^2 the robot is assumed to brake at (conservative)
    overspeed_margin: float = 0.05    # m/s measured speed may exceed the clearance cap by
    avoid_distance: float = 0.15      # m side gap below which steering bias kicks in
    avoid_gain: float = 0.6           # rad/s of bias at zero side gap, at full speed
    max_turn_while_blocked: float = 0.6  # rad/s cap for turning in place near obstacles
    turn_tolerance: float = math.radians(2.0)  # rad: a fixed turn is done this close to target
    min_turn_rate: float = 0.25       # rad/s: a fixed turn never creeps slower than this
    drive_tolerance: float = 0.01     # m: a fixed distance is done this close to target
    min_drive_speed: float = 0.05     # m/s: a fixed distance never creeps slower than this
    drive_decel: float = 0.4          # m/s^2 planned when easing off before a fixed distance
    heading_hold_gain: float = 1.5    # rad/s of steering per rad of drift on a fixed distance
    max_heading_hold: float = 0.3     # rad/s cap on that steering
    steer_gain: float = 1.5           # rad/s of steering per rad off a waypoint's heading
    max_steer: float = 0.8            # rad/s cap on that steering while rolling
    spin_above: float = math.radians(60.0)  # waypoint further off than this: turn in place first
    roll_below: float = math.radians(45.0)  # ...and start rolling again once within this


@dataclass
class Intent:
    linear: float = 0.0     # fraction of max_linear, -1..1
    angular: float = 0.0    # fraction of max_angular, -1..1 (+ = left / CCW)
    expires_at: float = 0.0  # monotonic seconds
    turn: float = 0.0       # rad to turn in place, then stop (+ = left); 0 = no fixed turn
    distance: float = 0.0   # m to drive straight, then stop (+ = forward); 0 = no fixed distance
    stop_distance: float = 0.0  # m: Claude's chosen stop_distance for this intent; 0 = default
    head: float = 0.0       # waypoint: rad to steer to, relative to the heading at the start
    travel: float = 0.0     # waypoint: m to travel along the way; 0 = no waypoint
    reason: str = ''


def limits_for(intent: Intent, limits: ControlLimits) -> ControlLimits:
    """The limits with the intent's own stop distance, keeping the same slow-down span."""
    stop = intent.stop_distance
    if stop <= 0.0 or stop == limits.stop_distance:
        return limits
    span = limits.slow_distance - limits.stop_distance
    return dataclasses.replace(limits, stop_distance=stop, slow_distance=stop + span)


@dataclass
class Perception:
    front: float | None = None       # fused clearance ahead (m), None = nothing seen
    rear: float | None = None        # clearance behind (m), None = nothing seen
    side_left: float | None = None   # gap beside left flank (m)
    side_right: float | None = None
    front_known: bool = False        # True when at least one fresh forward sensor exists
    rear_known: bool = False
    cliff_front: bool = False        # a cliff sensor sees an edge (drop) ahead
    cliff_rear: bool = False         # a cliff sensor sees an edge behind
    cliff_known: bool = True         # False when cliff sensors are enabled but silent
    front_closing: float | None = None  # m/s the gap ahead is really shrinking at (LiDAR)
    rear_closing: float | None = None   # m/s the gap behind is really shrinking at (LiDAR)


@dataclass
class ControllerState:
    linear: float = 0.0
    angular: float = 0.0
    flags: list = field(default_factory=list)
    turned: float = 0.0     # rad turned since the current intent arrived (from commanded rate)
    driven: float = 0.0     # m driven since the current intent arrived (from commanded speed)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def clearance_speed_cap(clearance, limits: ControlLimits) -> float:
    """Highest speed allowed for a given clearance, linear between stop and slow distance."""
    if clearance is None:
        return limits.max_linear
    if clearance <= limits.stop_distance:
        return 0.0
    span = max(1e-6, limits.slow_distance - limits.stop_distance)
    return limits.max_linear * clamp((clearance - limits.stop_distance) / span, 0.0, 1.0)


def stopping_distance(speed: float, limits: ControlLimits) -> float:
    """Distance (m) covered while reacting to and braking from ``speed`` (m/s)."""
    speed = max(0.0, speed)
    return speed * limits.reaction_time_s + speed * speed / (2.0 * max(1e-3, limits.brake_decel))


def avoidance_bias(side_left, side_right, speed_fraction, limits: ControlLimits) -> float:
    """Angular bias (rad/s) steering away from the closer side wall.

    Positive (turn left) when the right side is tight, and vice versa. Scales with
    forward speed so it never spins the robot while stopped.
    """
    def push(gap):
        if gap is None or gap >= limits.avoid_distance:
            return 0.0
        return 1.0 - max(0.0, gap) / limits.avoid_distance

    return limits.avoid_gain * speed_fraction * (push(side_right) - push(side_left))


def ramp(current: float, target: float, accel: float, decel: float, dt: float) -> float:
    """Rate-limit ``current`` toward ``target``; slowing down may use ``decel``."""
    slowing = abs(target) < abs(current) or (target * current < 0.0)
    step = (decel if slowing else accel) * dt
    if target > current:
        return min(target, current + step)
    return max(target, current - step)


def turn_remaining(intent: Intent, turned: float) -> float:
    """Angle (rad, >= 0 until overshoot) still to go on a fixed turn."""
    return abs(intent.turn) - math.copysign(1.0, intent.turn) * turned


def drive_remaining(intent: Intent, driven: float) -> float:
    """Distance (m, >= 0 until overshoot) still to go on a fixed distance."""
    return abs(intent.distance) - math.copysign(1.0, intent.distance) * driven


def steer_to(state: ControllerState, intent: Intent, limits: ControlLimits):
    """(v, w, flags) for a waypoint: roll along a smooth curve onto ``intent.head``.

    The robot keeps moving forward while it steers, slowing in the curve and easing off
    only near the end of the leg, so a new waypoint arriving before then just bends the
    path instead of stopping the robot. Only a waypoint far behind the robot's heading
    makes it turn in place first; it starts rolling again before it is lined up.
    """
    error = math.atan2(math.sin(intent.head - state.turned),
                       math.cos(intent.head - state.turned))
    remaining = intent.travel - state.driven
    if remaining <= limits.drive_tolerance:
        return 0.0, 0.0, ['waypoint_reached']
    spinning = abs(state.linear) < 1e-3 and abs(state.angular) > 1e-3
    if abs(error) > limits.spin_above or (spinning and abs(error) > limits.roll_below):
        rate = clamp(limits.steer_gain * abs(error), limits.min_turn_rate,
                     abs(clamp(intent.angular, -1.0, 1.0)) * limits.max_angular
                     or 0.5 * limits.max_angular)
        return 0.0, math.copysign(rate, error), ['turning_to_waypoint']
    speed = abs(clamp(intent.linear, -1.0, 1.0)) * limits.max_linear
    speed *= max(0.35, math.cos(error))                     # ease off in a tight curve
    speed = min(speed, max(limits.min_drive_speed,
                           math.sqrt(2.0 * limits.drive_decel * remaining)))
    w = clamp(limits.steer_gain * error, -limits.max_steer, limits.max_steer)
    return speed, w, []


def step(state: ControllerState, intent: Intent, p: Perception, limits: ControlLimits,
         now: float, dt: float) -> ControllerState:
    """Advance the controller one tick and return the new state."""
    flags = []
    limits = limits_for(intent, limits)

    if now >= intent.expires_at:
        v_target = w_target = 0.0
        if intent.expires_at > 0.0:
            flags.append('intent_expired')
    elif intent.travel:
        v_target, w_target, extra = steer_to(state, intent, limits)
        flags += extra
    elif intent.turn:
        # Fixed turn: in place, slowing so it can stop at the target angle without overshoot.
        v_target = 0.0
        remaining = turn_remaining(intent, state.turned)
        if remaining <= limits.turn_tolerance:
            w_target = 0.0
            flags.append('turn_complete')
        else:
            rate = abs(clamp(intent.angular, -1.0, 1.0)) * limits.max_angular
            stoppable = math.sqrt(2.0 * limits.accel_angular * 2.0 * remaining)
            rate = max(min(rate, stoppable), min(rate, limits.min_turn_rate))
            w_target = math.copysign(rate, intent.turn)
    elif intent.distance:
        # Fixed distance: straight, slowing so it can stop at the target without overshoot.
        remaining = drive_remaining(intent, state.driven)
        if remaining <= limits.drive_tolerance:
            v_target = w_target = 0.0
            flags.append('drive_complete')
        else:
            speed = abs(clamp(intent.linear, -1.0, 1.0)) * limits.max_linear
            stoppable = math.sqrt(2.0 * limits.drive_decel * remaining)
            speed = max(min(speed, stoppable), min(speed, limits.min_drive_speed))
            v_target = math.copysign(speed, intent.distance)
            # Hold the heading the drive started on: skid steering drifts as the sides slip.
            w_target = clamp(-limits.heading_hold_gain * state.turned,
                             -limits.max_heading_hold, limits.max_heading_hold)
    else:
        v_target = clamp(intent.linear, -1.0, 1.0) * limits.max_linear
        w_target = clamp(intent.angular, -1.0, 1.0) * limits.max_angular

    # 2. Clearance-based speed limits.
    if v_target > 0.0:
        cap = clearance_speed_cap(p.front, limits) if p.front_known else 0.0
        if not p.front_known:
            flags.append('no_forward_sensor')
        elif cap < v_target:
            flags.append('blocked_front' if cap == 0.0 else 'slowing_front')
        v_target = min(v_target, cap)
        # Speed governor: the cap above is in commanded m/s, but the motors may really be
        # running much faster. If the LiDAR sees the gap closing faster than the cap allows,
        # scale the command down by the same ratio.
        # Never below a creep, though: the motors can't go slower than min_duty allows, so
        # cutting further only drops the wheels into the deadband, where they brake to a
        # dead stop and then lurch off again (stop-go like a stalling car). Stopping is the
        # job of the stop distance and the emergency stop, which use the real speed.
        real = p.front_closing
        if (v_target > 0.0 and p.front is not None and real is not None
                and real > cap + limits.overspeed_margin):
            v_target = min(v_target, max(limits.min_drive_speed,
                                         max(0.0, state.linear) * cap / real))
            flags.append('overspeed_front')
    elif v_target < 0.0:
        # Never reverse blind: the LiDAR is the only sensor behind, and with every motor
        # command at min_duty or more, even a "crawl" really moves faster than commanded.
        cap = clearance_speed_cap(p.rear, limits) if p.rear_known else 0.0
        if not p.rear_known:
            flags.append('no_rear_sensor')
        elif cap < -v_target:
            flags.append('blocked_rear' if cap == 0.0 else 'slowing_rear')
        v_target = max(v_target, -cap)
        # The same speed governor as going forward, on the gap behind.
        real = p.rear_closing
        if (v_target < 0.0 and p.rear is not None and real is not None
                and real > cap + limits.overspeed_margin):
            v_target = max(v_target, min(-limits.min_drive_speed,
                                         min(0.0, state.linear) * cap / real))
            flags.append('overspeed_rear')

    # Edges: no travel toward a drop, and no travel at all if the cliff sensors are silent.
    # Turning in place stays allowed (the wheels don't move), and so does backing away.
    edge_ahead = p.cliff_front or not p.cliff_known
    edge_behind = p.cliff_rear or not p.cliff_known
    if v_target != 0.0 and not p.cliff_known:
        flags.append('no_cliff_sensor')
    if v_target > 0.0 and edge_ahead:
        v_target = 0.0
        if p.cliff_front:
            flags.append('cliff_front')
    elif v_target < 0.0 and edge_behind:
        v_target = 0.0
        if p.cliff_rear:
            flags.append('cliff_rear')

    near_edge = p.cliff_front or p.cliff_rear
    if v_target == 0.0 and abs(w_target) > limits.max_turn_while_blocked and (
            near_edge or (p.front is not None and p.front < limits.stop_distance)):
        w_target = math.copysign(limits.max_turn_while_blocked, w_target)

    # 3. Steering bias away from close side walls while moving forward.
    if v_target > 0.0:
        bias = avoidance_bias(p.side_left, p.side_right, v_target / limits.max_linear, limits)
        if bias:
            flags.append('steering_away_from_wall')
        w_target = clamp(w_target + bias, -limits.max_angular, limits.max_angular)

    # 4. Acceleration limits -> smooth motion.
    v = ramp(state.linear, v_target, limits.accel_linear, limits.decel_linear, dt)
    w = ramp(state.angular, w_target, limits.accel_angular, limits.accel_angular * 2.0, dt)

    # 5. Emergency stop overrides the ramp: stop once the robot could no longer brake before
    #    hard_stop_distance at the speed it is really doing (measured, if faster than asked).
    if v > 0.0 and p.front is not None:
        real = max(v, p.front_closing or 0.0)
        if p.front <= limits.hard_stop_distance + stopping_distance(real, limits):
            v = 0.0
            flags.append('emergency_stop_front')
    if v < 0.0 and (not p.rear_known or p.rear is not None and (
            p.rear <= limits.hard_stop_distance
            + stopping_distance(max(-v, p.rear_closing or 0.0), limits))):
        v = 0.0     # also when the rear sensor drops out mid-reverse: stop now, don't ramp
        flags.append('emergency_stop_rear')
    if v > 0.0 and edge_ahead:
        v = 0.0
        flags.append('emergency_stop_cliff_front')
    if v < 0.0 and edge_behind:
        v = 0.0
        flags.append('emergency_stop_cliff_rear')

    return ControllerState(linear=v, angular=w, flags=flags, turned=state.turned + w * dt,
                           driven=state.driven + v * dt)
