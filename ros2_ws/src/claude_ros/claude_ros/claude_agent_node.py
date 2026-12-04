#!/usr/bin/env python3
"""Claude decision layer: camera + fused range data -> high-level motion intent.

Runs Claude in a background thread at a low rate (one decision every ~1-3 s) and
publishes each decision on /claude/intent. It never drives the motors directly;
motion_controller_node executes intents smoothly and enforces the safety limits,
so API latency or an outage can never cause jerky or unsafe motion.

Subscribes:
  /camera/image_raw     sensor_msgs/Image   (RPi Camera via camera_ros)
  /perception/summary   std_msgs/String     (fused LiDAR + ultrasonic, from motion_controller)
Publishes:
  /claude/intent        std_msgs/String     (JSON, see claude_ros/intent.py)
  /claude/say           std_msgs/String     (words for people nearby; feed a TTS node)
  /claude/note          std_msgs/String     (each new memory note)

The robot's identity comes from the repository's CLAUDE.md; its memory notes are
kept in a JSON Lines file (memory_file) and replayed into every request.
"""
import base64
import collections
import json
import os
import threading
import time

import anthropic
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from claude_ros import intent as intent_mod
from claude_ros.memory import NoteStore

# The robot's identity (who it is, goals, hardware, senses, actions, personality,
# communication, memory) lives in the repository's CLAUDE.md and is loaded at start-up.
# These rules are the technical contract with the motion controller and stay in code.
OPERATING_RULES = """# Operating rules (from the control software)

Every {period:.0f} s or so you receive the latest camera frame (if the camera works) and a JSON \
message with:
- sensors: the fused view from the motion controller. lidar_sectors_m = nearest obstacle per \
45 degree sector (front, front_left, left, back_left, back, back_right, right, front_right), \
metres from the robot centre. front_clearance_m / rear_clearance_m = free space between the \
bumper and the nearest obstacle in the straight-line path (null = nothing seen). ultrasonic_m \
("clear" = nothing in range). controller_flags = what the safety layer is doing \
(blocked_front, slowing_front, emergency_stop_front, cliff_front, steering_away_from_wall, \
...). cliff = the downward edge sensors (edge_ahead / edge_behind true = the floor ends \
there), or a note that none are installed (then only your camera can spot drops). \
active_intent = the motion you chose last time, how long it has left and how far it has \
turned (turned_deg). heading.heading_deg = which way you face, in degrees from where you \
started (+ = left), measured by matching LiDAR scans (measured_by "lidar"; "commanded" means \
the LiDAR is down and it is only a rough guess). \
heading.turned_recently_deg = how far you turned over the last window_s seconds (+ = left): \
it shows when you are going round in circles. goal = the fixed turn or distance still running \
(null when none). last_goal = how your last fixed turn or distance really ended: what you \
asked, what the LiDAR measured, the error, how many small corrections the controller made, \
and result ("done", "blocked" = the safety layer stopped it, "replaced", "lost_count" = the \
robot spun far more than the LiDAR could follow, so it stopped and your heading is unreliable: \
look around before trusting heading_deg). calibration = what \
your body has learned about the current floor (turn_rate_scale and drive_speed_scale = real \
/ commanded speed; far from 1 means the floor is grabbing or slipping). A "stalled" flag \
means the wheels were driven but the LiDAR saw no motion.
- motor_power: the motors' current floor mode and PWM duty range.
- recent_decisions_oldest_first: your last few decisions, each with the front clearance and \
heading at the time. If you kept asking to move but the distances stayed the same, you are \
probably stalled.
- memory_notes: notes you saved earlier, oldest first.

Answer with one decision:
- linear: -1..1 fraction of max forward speed. angular: -1..1 fraction of max turn rate, \
positive turns left (counter-clockwise).
- turn_deg: to turn on the spot, give the angle here (-180..180, positive = left) and leave \
linear 0. The controller turns by that angle at about |angular| (0.5 if you give 0) and then \
stops by itself, and you decide again once it has finished, from a sharp image. Use 0 when \
you are not doing a fixed turn: driving, curving (linear with angular) or stopping.
- distance_m: to drive straight by a set distance, give it here in metres (-1..2, negative = \
backward) and leave turn_deg 0. The controller drives at about |linear| (0.4 if you give 0), \
holds its heading, slows near the end and stops by itself on the spot, and you decide again \
once it has finished. Use 0 for open-ended driving with linear and angular.
- duration_s: how long to hold this motion if no newer decision arrives. \
expected_next_decision_s says when your next decision is really due (thinking time \
included); the software holds open-ended driving at least that long, so you keep moving \
between decisions instead of stopping and starting. To be tentative, drive slower, not \
shorter.
- stop_distance_m: how close the safety layer lets you get to an obstacle in your path \
(ahead, or behind when reversing) before it stops you, 0.15-0.6 m; 0 = the default \
(limits.stop_distance_m shows the one in force). You know the scene, so choose it every \
decision: about 0.15-0.2 m to slip slowly through a doorway or a tight gap you have lined \
up with, 0.3 m for ordinary driving, 0.4-0.6 m in open space at speed, near people, pets, \
glass, or anywhere near stairs or a drop. The safety layer begins slowing about 0.7 m \
before it and still brakes early if you are moving faster than asked.
- reason: one short sentence, for the logs.
- say: words to speak to people nearby, or "" (most of the time).
- note: a new fact worth remembering for later, or "". Don't repeat notes you already have.
- floor: "carpet" or "hard_floor" to change the motor power mode, or "" to keep it. \
motor_power shows the current mode.

The motion controller ramps speed, slows near obstacles and stops on its own, so you choose \
direction and pace, not low-level safety. If front_clearance_m is within about 0.1 m of your \
stop distance or the front is blocked, turn in place (turn_deg) toward the most open sector \
rather than pushing forward. Reverse only when boxed in. If the sensors or image look \
unreliable, go slowly or stop.

Smooth driving: move like a careful driver, not in stop-start hops. Every fixed distance \
ends in a full stop and a pause while you decide again, so for ordinary travel cruise with \
open-ended linear and angular and steer a little each decision: curve gently toward where \
you want to go, ease off (smaller linear) as space gets tight, and keep going. Keep angular \
small while driving (about 0.3 or less, less on carpet, where you turn faster than asked). \
Use distance_m only to position precisely (lining up with a doorway, stopping at a spot), \
and turn_deg only when you must face a new direction.

Hitting targets: your motors have no encoders and behave differently on every floor, so \
never time a move ("full speed for 2 s") to cover an angle or a distance. Give the target \
itself (turn_deg, distance_m): the controller measures the move with the LiDAR, stops early \
by the coast it has learned for this floor, then checks and makes small corrections, so you \
end within a few degrees and a few centimetres on any floor. Read the distance off the \
sensors: to stop about 0.4 m short of something ahead, drive front_clearance_m minus 0.4. \
Check last_goal before your next move: if it was blocked, look at why instead of repeating \
it; if its error is still large, allow for it in the next target. Use open-ended linear and \
angular for smooth cruising and gentle curves when the exact distance doesn't matter.

Turning: turn on the spot only with turn_deg, never with angular and linear 0, because your \
decisions arrive seconds late and an open-ended spin overshoots (angular is for curving while \
you drive). Each lidar sector is 45 degrees, so to face a sector turn by its angle: \
front_left 45, left 90, back_left 135, back 180, and the negatives on the right. Prefer turns \
of 90 degrees or less. After a turn, drive: if front_clearance_m is 0.4 m or more, there is \
room to move, so go forward slowly (linear about 0.3), curving with angular toward the more \
open side if you like, even if a wall is in view further ahead; the safety layer slows and \
stops you near it. Turn again only if the front is under 0.4 m or the way ahead is a hazard \
(stairs, a person, a cable). consecutive_fixed_turns counts your fixed turns in a row: at 2, \
your next decision must not be another fixed turn. Once you have turned away from something, \
don't turn away from it a second time. If turned_recently_deg is beyond about +/-270, you are \
going round in circles: stop turning, pick the most open sector and drive toward it slowly, \
or stop and say you are stuck.

Edges: falling is the worst thing that can happen to you, and the LiDAR and front ultrasonic \
look straight ahead, so they cannot see a drop. If cliff.edge_ahead is true or the flags show \
cliff_front, back away slowly (linear about -0.3 for about 1 s), then turn away from the edge; \
never try forward again there. If you see stairs, a step down, a ledge or the \
edge of a table or platform in the image, stay well away (at least half a metre) and note it. \
If no cliff sensors are installed and there is no camera image, move only slowly (linear 0.3 or \
less) and only over floor you have already crossed.

Current mission: {mission}
"""

FALLBACK_IDENTITY = """You are a small, careful, curious differential-drive robot exploring \
indoors. Move smoothly, avoid obstacles, and remember what you see."""


def find_persona(explicit_path: str = '') -> str | None:
    """Locate the robot's CLAUDE.md.

    Order: the persona_file parameter, $ROBOT_PERSONA_FILE, then CLAUDE.md in a parent
    directory of this source file (works with colcon --symlink-install) or of the cwd.
    """
    candidates = [explicit_path, os.environ.get('ROBOT_PERSONA_FILE', '')]
    for start in (os.path.dirname(os.path.realpath(__file__)), os.getcwd()):
        d = start
        while True:
            candidates.append(os.path.join(d, 'CLAUDE.md'))
            parent = os.path.dirname(d)
            if parent == d:
                break
            d = parent
    for c in candidates:
        if c and os.path.isfile(os.path.expanduser(c)):
            return os.path.expanduser(c)
    return None


class ClaudeAgentNode(Node):
    def __init__(self):
        super().__init__('claude_agent')

        p = self.declare_parameter
        p('model', 'claude-opus-5-5')
        p('effort', 'low')
        p('max_tokens', 4096)
        p('refusal_fallback', True)
        p('decision_period_s', 2.0)
        p('request_timeout_s', 15.0)
        p('min_intent_duration_s', 1.0)
        p('max_intent_duration_s', 6.0)
        p('summary_timeout_s', 1.0)
        p('image_timeout_s', 1.0)
        p('image_topic', '/camera/image_raw')
        p('image_width', 512)
        p('image_height', 384)
        p('jpeg_quality', 75)
        p('history_length', 6)
        p('mission', 'Explore the area safely, heading for open space and avoiding obstacles.')
        p('persona_file', '')
        p('memory_file', '~/.ros/robot_memory/notes.jsonl')
        p('memory_recall', 30)
        p('memory_max_notes', 500)

        g = self.get_parameter
        self.model = g('model').value
        self.effort = g('effort').value
        self.max_tokens = int(g('max_tokens').value)
        self.period = float(g('decision_period_s').value)
        self.min_dur = float(g('min_intent_duration_s').value)
        self.max_dur = float(g('max_intent_duration_s').value)
        self.summary_timeout = float(g('summary_timeout_s').value)
        self.image_timeout = float(g('image_timeout_s').value)
        self._img_size = (int(g('image_width').value), int(g('image_height').value))
        self._jpeg_q = int(g('jpeg_quality').value)
        # Server-side refusal fallback is only accepted by these model families.
        self.use_fallback = bool(g('refusal_fallback').value) and self.model.startswith(
            ('claude-opus-5', 'claude-fable-5', 'claude-sonnet-5-5'))
        persona_path = find_persona(g('persona_file').value)
        if persona_path:
            with open(persona_path, encoding='utf-8') as f:
                identity = f.read()
            self.get_logger().info(f'Loaded robot identity from {persona_path}')
        else:
            identity = FALLBACK_IDENTITY
            self.get_logger().warn('CLAUDE.md not found: using a minimal built-in identity. '
                                   'Set persona_file or build with --symlink-install.')
        self.system_prompt = identity.strip() + '\n\n' + OPERATING_RULES.format(
            period=self.period, mission=g('mission').value)

        self.memory = NoteStore(g('memory_file').value, int(g('memory_max_notes').value))
        self.memory_recall = int(g('memory_recall').value)

        # Credentials come from ANTHROPIC_API_KEY (or an `ant auth login` profile).
        self._client = anthropic.Anthropic(
            timeout=float(g('request_timeout_s').value), max_retries=1)

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._image = None
        self._image_t = -1e9
        self._summary = None
        self._summary_t = -1e9
        self._motor_power = None
        self._history = collections.deque(maxlen=int(g('history_length').value))
        self._goal_sent_t = 0.0         # when the running fixed turn/distance was published
        self.max_goal_wait = 30.0       # never wait longer than this for one to finish
        self._goal_done_t = 0.0
        self._consecutive_turns = 0
        self._plan = ''                 # the plan Claude wrote last time, handed back to it
        self.settle_s = 0.2             # pause after a goal before taking the next image
        # Seconds between decisions while cruising (Claude's thinking time included), so
        # open-ended motion can be held until the next one instead of stopping in between.
        self._cycle_s = 2.0 * self.period
        self._cruise_t = 0.0            # when the last open-ended decision was published

        # Reliable, newest frame only: a ~1 MB frame is split into many UDP fragments, and
        # under load a best-effort reader loses one of them in nearly every frame.
        self.create_subscription(Image, g('image_topic').value, self._image_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String, '/perception/summary', self._summary_cb, 10)
        self._intent_pub = self.create_publisher(String, '/claude/intent', 10)
        self._say_pub = self.create_publisher(String, '/claude/say', 10)
        self._surface_pub = self.create_publisher(String, '/motor_driver/surface', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/motor_driver/power', self._power_cb, latched)
        self._note_pub = self.create_publisher(String, '/claude/note', 10)

        self._stop_evt = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info(
            f'Claude agent ready: model={self.model} effort={self.effort} '
            f'period={self.period:.1f}s fallback={self.use_fallback} '
            f'memory={len(self.memory)} notes in {self.memory.path}')

    # ── Inputs ────────────────────────────────────────────────────────────────

    def _image_cb(self, msg: Image):
        with self._lock:
            self._image, self._image_t = msg, time.monotonic()

    def _power_cb(self, msg: String):
        try:
            self._motor_power = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _summary_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._summary, self._summary_t = data, time.monotonic()

    # ── Decision loop (background thread) ─────────────────────────────────────

    def _loop(self):
        while not self._stop_evt.is_set() and rclpy.ok():
            t0 = time.monotonic()
            try:
                if self._goal_running():
                    self._stop_evt.wait(0.1)    # decide again once the fixed move is done
                    continue
                self._decide_once()
            except Exception as e:  # never let the thread die
                self.get_logger().error(f'Decision loop error: {e}')
                self._publish(intent_mod.stop_intent('agent error'))
            self._stop_evt.wait(max(0.0, self.period - (time.monotonic() - t0)))

    def _goal_running(self) -> bool:
        """True while a fixed turn or distance we published is still running.

        The controller measures it, corrects any error, and reports it done in the summary
        (goal = null, result in last_goal). Deciding mid-move would act on a blurred,
        out-of-date image and would cut the move short.
        """
        if not self._goal_sent_t:
            return False
        now = time.monotonic()
        with self._lock:
            summary, summary_t = self._summary, self._summary_t
        if now - self._goal_sent_t > self.max_goal_wait or summary is None:
            self._goal_sent_t = self._goal_done_t = 0.0
            return False
        if summary_t < self._goal_sent_t + 0.3:
            return True                 # the summary predates the goal: wait for a newer one
        if summary.get('goal'):
            return True
        if not self._goal_done_t:
            self._goal_done_t = now     # a moment more so the next image is sharp
        if now - self._goal_done_t < self.settle_s:
            return True
        self._goal_sent_t = self._goal_done_t = 0.0
        return False

    def _decide_once(self):
        now = time.monotonic()
        with self._lock:
            summary = self._summary if now - self._summary_t <= self.summary_timeout else None
            image = self._image if now - self._image_t <= self.image_timeout else None

        if summary is None:
            self.get_logger().warn('No fresh /perception/summary (is motion_controller running?)',
                                   throttle_duration_sec=5.0)
            return

        content = []
        b64 = self._encode_image(image) if image is not None else None
        if b64:
            content.append({'type': 'image', 'source': {
                'type': 'base64', 'media_type': 'image/jpeg', 'data': b64}})
        state = {
            'sensors': summary,
            'motor_power': self._motor_power or 'unknown',
            'camera': 'attached' if b64 else 'unavailable',
            'recent_decisions_oldest_first': list(self._history),
            'consecutive_fixed_turns': self._consecutive_turns,
            'your_plan_from_last_decision': self._plan or 'none yet',
            'expected_next_decision_s': round(self._cycle_s, 1),
            'memory_notes': self.memory.recent(self.memory_recall),
        }
        content.append({'type': 'text', 'text': json.dumps(state)})

        t_call = time.monotonic()
        response = self._call_claude(content)
        latency = time.monotonic() - t_call
        if self._stop_evt.is_set():
            return                      # shut down while Claude was thinking
        if response is None:
            self._publish(intent_mod.stop_intent('Claude unavailable'))
            return

        if response.stop_reason == 'refusal':
            self.get_logger().warn('Claude declined this request; stopping.')
            self._publish(intent_mod.stop_intent('refusal'))
            return
        text = next((b.text for b in response.content if b.type == 'text'), None)
        try:
            raw = json.loads(text)
            decision = intent_mod.normalise(raw, self.min_dur, self.max_dur)
            say, note = intent_mod.extras(raw)
        except (TypeError, ValueError, AttributeError) as e:
            self.get_logger().warn(f'Unparseable decision ({e}), stop_reason='
                                   f'{response.stop_reason}: {text!r}')
            self._publish(intent_mod.stop_intent('unparseable decision'))
            return

        self._plan = intent_mod.plan_of(raw)
        decision = intent_mod.hold_until_next(decision, self._cycle_s, self.max_dur)
        self._publish(decision)
        published = time.monotonic()
        if decision['turn_deg'] or decision['distance_m']:
            self._goal_sent_t = published
            self._cruise_t = 0.0
        else:
            # Learn the real time between open-ended decisions (fixed moves wait on purpose).
            if self._cruise_t:
                gap = min(published - self._cruise_t, self.max_dur)
                self._cycle_s = 0.7 * self._cycle_s + 0.3 * gap
            self._cruise_t = published
        self._consecutive_turns = self._consecutive_turns + 1 if decision['turn_deg'] else 0
        floor = raw.get('floor') if isinstance(raw, dict) else None
        current = (self._motor_power or {}).get('surface')
        if floor in ('hard_floor', 'carpet') and floor != current:
            self._surface_pub.publish(String(data=floor))
            self.get_logger().info(f'Switching motor power to {floor} mode')
        if say:
            self._say_pub.publish(String(data=say))
            self.get_logger().info(f'Says: "{say}"')
        if note:
            try:
                if self.memory.add(note):
                    self._note_pub.publish(String(data=note))
                    self.get_logger().info(f'Remembered: {note}')
            except OSError as e:
                self.get_logger().warn(f'Could not save note to {self.memory.path}: {e}')
        if self._history:
            # How the previous move turned out, seen now: what the safety layer did and
            # where it left the robot, so the same blocked move isn't tried again blindly.
            self._history[-1]['then'] = {
                'flags': summary.get('controller_flags'),
                'front_clearance_m': summary.get('front_clearance_m'),
                'heading_deg': (summary.get('heading') or {}).get('heading_deg')}
        entry = {k: decision[k] for k in ('linear', 'angular', 'turn_deg', 'distance_m',
                                          'stop_distance_m', 'reason')}
        entry['front_clearance_m_at_decision'] = summary.get('front_clearance_m')
        entry['heading_deg_at_decision'] = (summary.get('heading') or {}).get('heading_deg')
        self._history.append(entry)
        if decision['turn_deg']:
            motion = f'turn {decision["turn_deg"]:+.0f}deg at {abs(decision["angular"]):.2f}'
        elif decision['distance_m']:
            motion = f'drive {decision["distance_m"]:+.2f}m at {abs(decision["linear"]):.2f}'
        else:
            motion = (f'lin={decision["linear"]:+.2f} ang={decision["angular"]:+.2f} '
                      f'for {decision["duration_s"]:.1f}s')
        if decision['stop_distance_m']:
            motion += f' stop@{decision["stop_distance_m"]:.2f}m'
        self.get_logger().info(f'[{latency:.1f}s] {motion} | {decision["reason"]}')
        if self._plan:
            self.get_logger().info(f'Plan: {self._plan}')

    def _call_claude(self, content):
        kwargs = dict(
            model=self.model,
            max_tokens=self.max_tokens,
            system=self.system_prompt,
            messages=[{'role': 'user', 'content': content}],
            output_config={
                'effort': self.effort,
                'format': {'type': 'json_schema', 'schema': intent_mod.DECISION_SCHEMA},
            },
        )
        try:
            if self.use_fallback:
                return self._client.beta.messages.create(
                    betas=['server-side-fallback-2026-07-01'], fallbacks='default', **kwargs)
            return self._client.messages.create(**kwargs)
        except anthropic.AuthenticationError:
            self.get_logger().error('Anthropic authentication failed: set ANTHROPIC_API_KEY.',
                                    throttle_duration_sec=30.0)
        except anthropic.RateLimitError:
            self.get_logger().warn('Rate limited by the Claude API; consider a longer '
                                   'decision_period_s.', throttle_duration_sec=10.0)
        except anthropic.BadRequestError as e:
            self.get_logger().error(f'Claude API rejected the request: {e}',
                                    throttle_duration_sec=30.0)
        except anthropic.APIStatusError as e:
            self.get_logger().warn(f'Claude API error {e.status_code}: {e}')
        except anthropic.APIConnectionError as e:
            self.get_logger().warn(f'Cannot reach the Claude API: {e}', throttle_duration_sec=10.0)
        return None

    def _encode_image(self, msg: Image):
        try:
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            img = cv2.resize(img, self._img_size, interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_q])
            return base64.b64encode(buf.tobytes()).decode('ascii') if ok else None
        except Exception as e:
            self.get_logger().warn(f'Image encode failed ({msg.encoding}): {e}',
                                   throttle_duration_sec=10.0)
            return None

    def _publish(self, decision: dict):
        if self._stop_evt.is_set() or not rclpy.ok():
            return                      # shutting down: a late reply must not publish
        self._intent_pub.publish(String(data=intent_mod.encode(decision)))

    def shutdown(self):
        self._stop_evt.set()
        self._thread.join(timeout=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = ClaudeAgentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
