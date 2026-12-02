#!/usr/bin/env python3
"""Find the lowest motor power (PWM duty) that still drives Ratangga, measured with its sensors.

Every non-zero wheel command gets at least the floor's ``*_min_duty``, so that number is the
robot's slowest real speed. Set too high, the robot can't drive slowly: near anything, the
safety layer has to stop it and start it again (jerky, stop-start driving). This tool steps the
duty down, drives a short burst forward and back at each step through the normal safety layer,
measures how far the robot really moved, and reports the lowest duty that still moves it.

Put the robot on the floor you want to measure, pointing at a wall or a large piece of
furniture 1.5-3 m straight ahead, with about 0.8 m clear behind. Then:

    ros2 launch claude_ros robot.launch.py use_agent:=false use_camera:=false surface:=carpet
    python3 ~/LLM-Controlled-Robot/tools/find_min_duty.py              # in a second terminal

(surface:=hard_floor on a hard floor: the result is for the floor mode the motors are in.)
Add --dry-run to check everything is connected without moving, and --turn to measure turning
on the spot instead (it needs more power than driving: *_spin_min_duty in robot.yaml).

It moves forward and back by a few centimetres to about 0.5 m at each step and stays in about
the same place (with --turn, it turns 45 degrees left and back on the spot at each step).
Ctrl+C stops it at once; the motor settings are put back either way. Copy the recommended
value into ros2_ws/src/claude_ros/config/robot.yaml (hard_floor_min_duty or carpet_min_duty,
or the *_spin_min_duty ones with --turn, for the floor you tested).
"""
import argparse
import json
import statistics
import sys
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.node import Node
from std_msgs.msg import String

BURST_S = 0.4            # forward drive at each duty step
RETURN_MAX_S = 2.0       # back up until the front is where it started, for at most this long
SETTLE_S = 1.2           # wait for the robot to stop, then measure
MIN_START_M = 1.2        # front clearance needed before a forward burst
ABORT_FRONT_M = 0.9      # stop a burst if the front gets this close
STALL_M = 0.03           # moved less than this: the wheels stalled
TURN_DEG = 45.0          # --turn: a fixed turn this size, left then back
TURN_TOLERANCE_DEG = 5.0  # --turn: it must end this close to the angle to count
STALL_DEG = 1.0          # --turn: turn_burst returns 0 for a failed turn


class DutyProbe(Node):
    def __init__(self):
        super().__init__('find_min_duty')
        self._summary = None
        self._summary_t = 0.0
        self.create_subscription(String, '/perception/summary', self._summary_cb, 10)
        self._intent = self.create_publisher(String, '/claude/intent', 10)
        self._set = self.create_client(SetParametersAtomically,
                                       '/motor_driver/set_parameters_atomically')
        self._get = self.create_client(GetParameters, '/motor_driver/get_parameters')

    def _summary_cb(self, msg):
        try:
            self._summary, self._summary_t = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    # ── ROS helpers ──────────────────────────────────────────────────────────

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5.0):
            sys.exit(f'{client.srv_name} not found: is the robot launch running?')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            sys.exit(f'{client.srv_name} did not answer.')
        return future.result()

    def get_duty(self):
        req = GetParameters.Request(names=['min_duty', 'max_duty', 'surface'])
        v = self.call(self._get, req).values
        return v[0].double_value, v[1].double_value, v[2].string_value

    def set_duty(self, min_duty, max_duty):
        def param(name, value):
            return Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
        req = SetParametersAtomically.Request(
            parameters=[param('min_duty', min_duty), param('max_duty', max_duty)])
        result = self.call(self._set, req).result
        if not result.successful:
            raise RuntimeError(f'motor_driver refused duty {min_duty}-{max_duty}: {result.reason}')

    def drive(self, linear, seconds, reason, back_to=None, angular=0.0, heading_back=None):
        """Drive for ``seconds``; stop early once back at ``back_to`` / ``heading_back``."""
        msg = String(data=json.dumps({'linear': linear, 'angular': angular, 'turn_deg': 0.0,
                                      'distance_m': 0.0, 'duration_s': 0.5, 'reason': reason}))
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._intent.publish(msg)
            self.spin_for(0.1)
            front = self.front()
            if linear > 0 and front is not None and front < ABORT_FRONT_M:
                break
            if back_to is not None and front is not None and front >= back_to:
                break
            h = self.heading()
            if heading_back is not None and h is not None and (
                    (angular < 0 and h <= heading_back) or (angular > 0 and h >= heading_back)):
                break
        self.stop()

    def stop(self):
        self._intent.publish(String(data=json.dumps(
            {'linear': 0.0, 'angular': 0.0, 'duration_s': 0.5, 'reason': 'duty probe stop'})))

    # ── Measurement ──────────────────────────────────────────────────────────

    def front(self):
        s = self._summary
        if s is None or time.monotonic() - self._summary_t > 1.0:
            return None
        return s.get('front_clearance_m')

    def heading(self):
        """Heading in degrees from the LiDAR (None when it is only a guess)."""
        s = self._summary
        if s is None or time.monotonic() - self._summary_t > 1.0:
            return None
        h = s.get('heading') or {}
        return h.get('heading_deg') if h.get('measured_by') == 'lidar' else None

    def still_heading(self):
        samples = []
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self.spin_for(0.1)
            h = self.heading()
            if h is not None:
                samples.append(h)
        return statistics.median(samples) if samples else None

    def goal_result(self, sent_t, timeout):
        """Wait for the fixed turn sent at ``sent_t`` to end; return its last_goal, or None."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin_for(0.2)
            s = self._summary
            if s and self._summary_t > sent_t + 0.5 and not s.get('goal') and s.get('last_goal'):
                return s['last_goal']
        return None

    def turn_burst(self, duty):
        """A real 45 deg turn on the spot at ``duty`` %, then back.

        Short bursts overstate what works: the wheels can break free for a moment but not
        keep the robot turning, and a fixed turn's small, slow corrections need the most
        power of all. So this runs the same fixed turn Claude uses and checks how it ended.
        Returns degrees turned (0 when it stalled or lost count), or None to stop.
        """
        if self.heading() is None:
            print('  No LiDAR heading: stopping.')
            return None
        results = []
        for angle in (TURN_DEG, -TURN_DEG):
            msg = {'turn_deg': angle, 'angular': 0.5, 'duration_s': 6.0,
                   'reason': f'duty probe {duty:.0f}% turn'}
            sent = time.monotonic()
            self._intent.publish(String(data=json.dumps(msg)))
            goal = self.goal_result(sent, 15.0)
            self.spin_for(SETTLE_S)
            ok = goal and goal.get('result') == 'done' and goal.get('measured_by') == 'lidar'
            results.append(abs(goal['turned_deg']) if ok else 0.0)
            if not ok:
                break
        turned = min(results)
        # Count it only if both turns ended within TURN_TOLERANCE_DEG of the angle.
        return turned if turned >= TURN_DEG - TURN_TOLERANCE_DEG else 0.0

    def still_front(self):
        """Median front clearance over half a second, standing still."""
        samples = []
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self.spin_for(0.1)
            f = self.front()
            if f is not None:
                samples.append(f)
        return statistics.median(samples) if samples else None

    def burst(self, duty):
        """Forward then back at ``duty`` %. Returns metres moved forward, or None to stop."""
        f0 = self.still_front()
        if f0 is None:
            print('  No front clearance reading (LiDAR/ultrasonic): stopping.')
            return None
        if f0 < MIN_START_M:
            print(f'  Only {f0:.2f} m clear ahead (need {MIN_START_M} m): stopping. Move the '
                  'robot back from the wall and run again.')
            return None
        self.drive(0.3, BURST_S, f'duty probe {duty:.0f}% forward')
        self.spin_for(SETTLE_S)
        f1 = self.still_front()
        moved = None if f1 is None else f0 - f1
        # Back up to where it started (it coasts a little, so aim 3 cm short).
        self.drive(-0.3, RETURN_MAX_S, f'duty probe {duty:.0f}% back', back_to=f0 - 0.03)
        self.spin_for(SETTLE_S)
        return moved


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--start', type=float, default=80.0, help='first duty %% to try')
    ap.add_argument('--step', type=float, default=5.0, help='duty %% to lower by each step')
    ap.add_argument('--lowest', type=float, default=25.0, help='never go below this duty %%')
    ap.add_argument('--turn', action='store_true',
                    help='measure turning on the spot instead of driving straight')
    ap.add_argument('--dry-run', action='store_true',
                    help='check the connection and settings without moving the robot')
    args = ap.parse_args()

    rclpy.init()
    probe = DutyProbe()
    min0, max0, surface = probe.get_duty()
    print(f'Floor mode: {surface}. Testing duties from {args.start:.0f}% down; '
          'Ctrl+C stops at once.\n')
    unit, stall = ('deg', STALL_DEG) if args.turn else ('m', STALL_M)
    heading = (f'turned (of {TURN_DEG:.0f} deg; 0 = failed)' if args.turn
               else 'moved forward in one burst')
    print(' duty   ' + heading)
    results = []
    try:
        probe.spin_for(1.0)                     # collect a fresh summary first
        if args.dry_run:
            probe.set_duty(args.start, args.start)
            got = probe.get_duty()
            print(f'Dry run: front clearance {probe.still_front()} m; duty set to '
                  f'{got[0]:.0f}-{got[1]:.0f}% without moving.')
            return
        duty = args.start
        while duty >= args.lowest:
            probe.set_duty(duty, duty)          # every wheel command runs at exactly this duty
            moved = probe.turn_burst(duty) if args.turn else probe.burst(duty)
            if moved is None:
                break
            mark = '   <- stalled' if moved < stall else ''
            print(f' {duty:4.0f}%  {moved:+.2f} {unit}{mark}')
            results.append((duty, moved))
            if moved < stall:
                break
            duty -= args.step
    except KeyboardInterrupt:
        print('\nStopped.')
    finally:
        probe.stop()
        try:
            probe.set_duty(min0, max0)
            print(f'\nMotor settings put back (min_duty {min0:.0f}, max_duty {max0:.0f}).')
        except (RuntimeError, SystemExit) as e:
            print(f'\nCould not put the motor settings back ({e}): restart the robot launch.')
        probe.destroy_node()
        rclpy.try_shutdown()

    if args.dry_run:
        return
    moving = [d for d, m in results if m >= stall]
    if not moving:
        print('No duty moved the robot: check the motor battery and the L298N power switch.')
        return
    lowest = min(moving)
    stalled = [d for d, m in results if m < stall]
    if not stalled:
        print(f'Still moving at {lowest:.0f}%, and no stall found yet, so no recommendation. '
              f'Run again with --start {lowest - args.step:.0f} to go lower.')
        return
    recommend = min(100.0, lowest + 5.0)
    key = ('carpet' if surface == 'carpet' else 'hard_floor') + (
        '_spin_min_duty' if args.turn else '_min_duty')
    print(f'Lowest duty that moved the robot: {lowest:.0f}%. Recommended {key}: '
          f'{recommend:.0f} (5 above, for a margin).')


if __name__ == '__main__':
    main()
