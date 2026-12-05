#!/usr/bin/env python3
"""A pretend Ratangga in a pretend flat, for trying the dashboard without the robot.

    ros2 launch claude_ros dashboard.launch.py demo:=true

Publishes what the real robot publishes (/scan, /odom, /perception/summary, the agent's
topics and a camera preview) while it drives a fixed tour of two rooms. Give it any mission
from the dashboard and it does the tour; "stop" or the STOP button stops it. Its odometry is
deliberately a little wrong, like the real robot's, so you can see the mapper correct it.

It refuses to start if a real motion controller is on the network, because both would
publish the same topics. Use a different ROS_DOMAIN_ID for the demo if the robot is on.
"""
import json
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String

try:
    import cv2
except ImportError:         # no camera picture then; everything else works
    cv2 = None

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def _box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


# A living room (x -1.2..3.8) and a kitchen (x 3.9..6.9), joined by a 0.9 m doorway.
# Each wall: ((x1, y1), (x2, y2)), colour for the camera picture (BGR).
WALL, SOFA, TABLE, UNIT = (196, 210, 222), (150, 90, 60), (60, 110, 170), (90, 160, 90)
WORLD = (
    [(s, WALL) for s in [((-1.2, -1.6), (3.8, -1.6)), ((-1.2, 2.4), (3.8, 2.4)),
                         ((-1.2, -1.6), (-1.2, 2.4)),
                         ((3.8, -1.6), (3.8, 0.2)), ((3.8, 1.1), (3.8, 2.4)),
                         ((3.9, -1.6), (3.9, 0.2)), ((3.9, 1.1), (3.9, 2.4)),
                         ((3.8, 0.2), (3.9, 0.2)), ((3.8, 1.1), (3.9, 1.1)),
                         ((3.9, -1.6), (6.9, -1.6)), ((3.9, 2.4), (6.9, 2.4)),
                         ((6.9, -1.6), (6.9, 2.4))]]
    + [(s, SOFA) for s in _box(-1.0, 1.4, 0.9, 2.2)]
    + [(s, TABLE) for s in _box(1.4, -0.6, 2.2, 0.1)]
    + [(s, UNIT) for s in _box(5.9, -1.5, 6.8, 0.6)]
)
# The tour: (x, y, what the "agent" says it is doing on the way there).
TOUR = [
    (1.0, 0.8, 'Open floor ahead; heading into the room to look around'),
    (2.8, 1.3, 'Curving right of the sofa toward the far wall'),
    (2.9, -1.0, 'Passing the table on its right, keeping 20 cm clear'),
    (0.2, -1.0, 'Following the south wall back west'),
    (-0.5, 0.6, 'Checking the corner by the sofa'),
    (1.2, 0.65, 'Room explored; lining up with the doorway on the east wall'),
    (3.3, 0.65, 'Doorway is straight ahead, 0.9 m wide; aiming for its middle'),
    (4.6, 0.65, 'Through the doorway: frame now behind me, room opens out'),
    (5.3, 1.6, 'This looks like a kitchen: cupboards and a worktop on the right'),
    (5.2, -1.0, 'Sweeping the kitchen past the cupboards'),
    (4.4, -0.2, 'Kitchen seen; returning toward the doorway'),
]
SAYS = {6: '', 8: 'Hello kitchen!'}
NOTES = {5: 'Doorway in the middle of the east wall of the living room leads to the kitchen.',
         9: 'Kitchen: cupboards along the east wall; hard floor.'}
SPEED, TURN_RATE = 0.25, 0.9          # m/s, rad/s


def raycast(x, y, angles, max_range=8.0):
    """Range and segment index along each world-frame angle."""
    a = np.asarray(angles)[:, None]
    dx, dy = np.cos(a), np.sin(a)
    seg = np.array([s for s, _ in WORLD])                    # (S, 2, 2)
    x1, y1 = seg[:, 0, 0][None, :], seg[:, 0, 1][None, :]
    ex, ey = (seg[:, 1, 0] - seg[:, 0, 0])[None, :], (seg[:, 1, 1] - seg[:, 0, 1])[None, :]
    den = dx * ey - dy * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((x1 - x) * ey - (y1 - y) * ex) / den
        u = ((x1 - x) * dy - (y1 - y) * dx) / den
    t = np.where((np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    idx = np.argmin(t, axis=1)
    r = t[np.arange(t.shape[0]), idx]
    return np.minimum(r, np.inf), idx, (r > max_range)


class FakeRobot(Node):
    def __init__(self):
        super().__init__('fake_robot')
        self.declare_parameter('mission', '')        # start with this mission ('' = wait)
        self.x, self.y, self.th = 0.0, 0.0, 0.0
        self.ox, self.oy, self.oth = 0.0, 0.0, 0.0    # odometry: deliberately a bit off
        self.v = self.w = 0.0
        self.mission, self.leg, self.status = '', 0, 'waiting'
        self.surface = 'hard_floor'
        self.t0 = time.monotonic()
        self.last_decision = 0.0

        pub = self.create_publisher
        self.scan_pub = pub(LaserScan, '/scan', 10)
        self.odom_pub = pub(Odometry, '/odom', 10)
        self.summary_pub = pub(String, '/perception/summary', 10)
        self.status_pub = pub(String, '/claude/mission_status', LATCHED)
        self.decision_pub = pub(String, '/claude/decision', 10)
        self.say_pub = pub(String, '/claude/say', 10)
        self.note_pub = pub(String, '/claude/note', 10)
        self.power_pub = pub(String, '/motor_driver/power',
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.camera_pub = pub(CompressedImage, '/camera/preview/compressed', 2)
        self.create_subscription(String, '/claude/mission', self._mission_cb, 10)
        self.create_subscription(String, '/claude/intent', self._intent_cb, 10)
        self.create_subscription(String, '/motor_driver/surface', self._surface_cb, 10)

        self._publish_power()
        self._report('waiting', 'no mission')
        self.create_timer(0.05, self._step)
        self.create_timer(0.1, self._scan)
        self.create_timer(0.2, self._summary)
        self.create_timer(0.2, self._camera)
        self.create_timer(2.0, self._check_alone)
        first = str(self.get_parameter('mission').value)
        if first:
            self._start(first)
        self.get_logger().info('Fake robot ready: a pretend flat, waiting for a mission.')

    def _check_alone(self):
        if 'motion_controller' in self.get_node_names():
            self.get_logger().error('A real robot is on this network: stopping the fake one. '
                                    'Use another ROS_DOMAIN_ID for the demo.')
            raise SystemExit(1)

    # ── Commands ──
    def _mission_cb(self, msg):
        text = ' '.join(msg.data.split())
        if text.lower() in ('', 'none', 'stop', 'wait', 'idle', 'cancel'):
            self.mission, self.v, self.w = '', 0.0, 0.0
            self._report('waiting', 'no mission')
        else:
            self._start(text)

    def _start(self, text):
        self.mission, self.leg = text, 0
        self._report('working', 'started')

    def _intent_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if not any(d.get(k) for k in ('linear', 'angular', 'turn_deg', 'distance_m', 'travel_m')):
            self.v = self.w = 0.0

    def _surface_cb(self, msg):
        if msg.data in ('hard_floor', 'carpet'):
            self.surface = msg.data
            self._publish_power()

    def _publish_power(self):
        self.power_pub.publish(String(data=json.dumps({'surface': self.surface})))

    def _report(self, status, detail):
        self.status = status
        self.status_pub.publish(String(data=json.dumps(
            {'mission': self.mission, 'status': status, 'detail': detail})))

    # ── Simulation ──
    def _step(self):
        dt = 0.05
        if self.status == 'working':
            tx, ty, why = TOUR[self.leg]
            dist = math.hypot(tx - self.x, ty - self.y)
            err = math.atan2(math.sin(math.atan2(ty - self.y, tx - self.x) - self.th),
                             math.cos(math.atan2(ty - self.y, tx - self.x) - self.th))
            self.w = max(-TURN_RATE, min(TURN_RATE, 2.5 * err))
            self.v = SPEED * max(0.0, math.cos(err)) ** 2 * min(1.0, dist / 0.3 + 0.3)
            now = time.monotonic()
            if now - self.last_decision > 2.5:
                self.last_decision = now
                self._decide(math.degrees(err), dist, why)
            if dist < 0.12:
                self.leg += 1
                if self.leg in SAYS and SAYS[self.leg]:
                    self.say_pub.publish(String(data=SAYS[self.leg]))
                if self.leg in NOTES:
                    self.note_pub.publish(String(data=NOTES[self.leg]))
                if self.leg >= len(TOUR):
                    self.v = self.w = 0.0
                    done = "I've explored the living room and the kitchen."
                    self.say_pub.publish(String(data=done))
                    self._report('done', done)
        else:
            self.v = self.w = 0.0
        self.th += self.w * dt
        self.x += self.v * dt * math.cos(self.th)
        self.y += self.v * dt * math.sin(self.th)
        # Odometry: turns read 4 % long and distances 6 % short, as on a slippery floor.
        self.oth += 1.04 * self.w * dt
        self.ox += 0.94 * self.v * dt * math.cos(self.oth)
        self.oy += 0.94 * self.v * dt * math.sin(self.oth)
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.ox, self.oy
        odom.pose.pose.orientation.z = math.sin(self.oth / 2)
        odom.pose.pose.orientation.w = math.cos(self.oth / 2)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(odom)

    def _decide(self, err_deg, dist, why):
        motion = f'go {round(err_deg) or 0:+d}deg {min(2.0, dist):.2f}m at 0.50 stop@0.30m'
        nxt = TOUR[self.leg + 1][2] if self.leg + 1 < len(TOUR) else 'Finish the tour'
        self.decision_pub.publish(String(data=json.dumps(
            {'motion': motion, 'reason': why, 'plan': nxt, 'latency_s': 2.1,
             'status': 'working'})))

    def _ranges(self, n=360):
        angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
        r, _, far = raycast(self.x, self.y, angles + self.th)
        r = r + np.random.normal(0.0, 0.008, n)
        r[far] = 0.0                      # like the D05: no return reads 0
        return angles, r

    def _scan(self):
        angles, r = self._ranges()
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_link'
        msg.angle_min, msg.angle_increment = float(angles[0]), float(angles[1] - angles[0])
        msg.angle_max = float(angles[-1])
        msg.range_min, msg.range_max = 0.05, 8.0
        msg.scan_time = 0.1
        msg.ranges = r.astype(np.float32).tolist()
        self.scan_pub.publish(msg)

    def _summary(self):
        angles, r = self._ranges(72)
        r = np.where(r > 0, r, 8.0)

        def nearest(deg, half=22.5):
            d = np.abs(np.degrees(np.arctan2(np.sin(angles - math.radians(deg)),
                                             np.cos(angles - math.radians(deg)))))
            return round(float(r[d <= half].min()), 2)
        front = max(0.0, nearest(0, 8) - 0.1)
        summary = {
            'lidar_ok': True, 'ultrasonic_ok': True,
            'lidar_sectors_m': {n: nearest(d) for n, d in (
                ('front', 0), ('front_left', 45), ('left', 90), ('back_left', 135),
                ('back', 180), ('back_right', -135), ('right', -90), ('front_right', -45))},
            'ultrasonic_m': round(front, 2) if front < 2.0 else 'clear',
            'front_clearance_m': round(front, 2),
            'rear_clearance_m': round(max(0.0, nearest(180, 8) - 0.1), 2),
            'cliff': 'no cliff sensors installed: watch the camera for edges',
            'velocity': {'linear_mps': round(self.v, 3), 'angular_radps': round(self.w, 3)},
            'heading': {'heading_deg': round(math.degrees(math.atan2(math.sin(self.oth),
                                                                     math.cos(self.oth)))),
                        'turned_recently_deg': 0, 'window_s': 20.0, 'measured_by': 'lidar'},
            'controller_flags': [], 'goal': None, 'last_goal': None,
            'calibration': {'floor': self.surface},
        }
        self.summary_pub.publish(String(data=json.dumps(summary)))

    def _camera(self):
        """A simple 3D-ish picture of what is ahead, built from the walls (60 deg wide)."""
        if cv2 is None or self.camera_pub.get_subscription_count() == 0:
            return
        w, h = 320, 240
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[:h // 2] = (70, 60, 55)                              # ceiling
        img[h // 2:] = np.linspace(90, 150, h - h // 2)[:, None, None].astype(np.uint8)
        cols = np.radians(np.linspace(30, -30, w))
        r, idx, far = raycast(self.x, self.y, cols + self.th)
        r = r * np.cos(cols)                                    # no fish-eye
        for c in range(w):
            if far[c] or not np.isfinite(r[c]):
                continue
            colour = WORLD[idx[c]][1]
            wall_h = WALL_H if colour == WALL else 0.45
            top = int(h / 2 - (wall_h - 0.12) * 260 / r[c])
            bottom = int(h / 2 + 0.12 * 260 / r[c])
            shade = max(0.35, min(1.0, 1.4 / (0.6 + r[c])))
            img[max(0, top):min(h, bottom), c] = [int(v * shade) for v in colour]
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.format, msg.data = 'jpeg', buf.tobytes()
            self.camera_pub.publish(msg)


WALL_H = 1.2        # m: walls are drawn this tall, furniture lower


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        try:                            # a second Ctrl+C during clean-up is harmless
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
