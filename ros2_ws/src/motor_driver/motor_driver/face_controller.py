#!/usr/bin/env python3
"""
Face-controlled replacement for keyboard_controller.py.

Publishes std_msgs/String commands on topic `motor_command`, driven by face movement
(using MediaPipe Face Landmarker), and still subscribes to `ultrasonic_data`
(example_interfaces/Float64) for logging.

Mapping (movement relative to a baseline):
- Head down  -> "forward"
- Head up    -> "backward"
- Head left  -> "left"
- Head right -> "right"
- Return near baseline OR face lost -> "stop"

Optional (depth / distance to camera via ear-to-ear distance):
- Move closer to camera -> "increase"
- Move farther          -> "decrease"

Design notes:
- No keyboard input is required (baseline is auto-calibrated).
- A debug video window can be enabled via ROS parameter `show_video:=true`.
"""

import os
import time
import threading
from collections import deque
from typing import Optional, Tuple

import cv2
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from example_interfaces.msg import Float64


class FaceController(Node):
    """
    Kept class name for drop-in compatibility with your existing launch/entrypoints.
    This is now a face-based controller.
    """

    def __init__(self):
        super().__init__('face_controller')

        # --- ROS I/O ---
        self.publisher = self.create_publisher(String, 'motor_command', 10)
        self.subscriber = self.create_subscription(
            Float64, 'ultrasonic_data', self.listener_callback, 10
        )

        # --- Parameters (tune without editing code) ---
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('model_path', 'face_landmarker.task')
        self.declare_parameter('num_faces', 1)
        self.declare_parameter('show_video', False)
        self.declare_parameter('flip_image', True)

        # Movement thresholds (normalised image coords)
        self.declare_parameter('xy_thresh', 0.020)          # trigger movement
        self.declare_parameter('xy_return_thresh', 0.008)   # neutral zone to stop

        # Depth thresholds (relative change in ear-to-ear distance)
        self.declare_parameter('z_thresh', 0.080)           # ~8% closer/farther triggers
        self.declare_parameter('z_return_thresh', 0.030)    # neutral zone

        # Output rate control
        self.declare_parameter('hold_interval', 0.10)       # seconds between repeats while holding

        # Baseline calibration
        self.declare_parameter('baseline_frames', 30)       # frames to average for baseline
        self.declare_parameter('baseline_max_staleness', 2.0)  # if face lost this long, baseline resets

        # Safety
        self.declare_parameter('stop_on_face_lost', True)
        self.declare_parameter('face_lost_timeout', 0.5)    # seconds without face -> stop

        # Resolve params
        self._cam_index = int(self.get_parameter('camera_index').value)
        self._model_path = str(self.get_parameter('model_path').value)
        self._num_faces = int(self.get_parameter('num_faces').value)
        self._show_video = bool(self.get_parameter('show_video').value)
        self._flip = bool(self.get_parameter('flip_image').value)

        self._xy_thresh = float(self.get_parameter('xy_thresh').value)
        self._xy_return = float(self.get_parameter('xy_return_thresh').value)
        self._z_thresh = float(self.get_parameter('z_thresh').value)
        self._z_return = float(self.get_parameter('z_return_thresh').value)
        self._hold_interval = float(self.get_parameter('hold_interval').value)

        self._baseline_frames = int(self.get_parameter('baseline_frames').value)
        self._baseline_max_staleness = float(self.get_parameter('baseline_max_staleness').value)

        self._stop_on_face_lost = bool(self.get_parameter('stop_on_face_lost').value)
        self._face_lost_timeout = float(self.get_parameter('face_lost_timeout').value)

        # If you're on SSH/headless, forcing imshow will crash — auto-disable unless explicitly enabled and DISPLAY exists.
        if self._show_video and not os.environ.get('DISPLAY'):
            self.get_logger().warn("show_video:=true but no DISPLAY found; disabling video window.")
            self._show_video = False

        # --- MediaPipe setup ---
        if not os.path.exists(self._model_path):
            self.get_logger().warn(
                f"Model file '{self._model_path}' not found. "
                f"Put face_landmarker.task next to this script or pass model_path:=/abs/path/to/task"
            )

        base_options = python.BaseOptions(model_asset_path=self._model_path)
        options = vision.FaceLandmarkerOptions(
            base_options=base_options,
            output_face_blendshapes=False,
            output_facial_transformation_matrixes=False,
            num_faces=self._num_faces,
        )
        self._detector = vision.FaceLandmarker.create_from_options(options)

        # --- State ---
        self._running = True
        self._baseline: Optional[Tuple[float, float, float]] = None  # (mean_x, mean_y, ear_dist_norm)
        self._baseline_buf = deque(maxlen=max(5, self._baseline_frames))
        self._baseline_last_seen_time: Optional[float] = None

        self._current_cmd: Optional[str] = None
        self._last_pub_time = 0.0
        self._last_face_time: Optional[float] = None

        # Start vision loop in background (never block __init__)
        self.get_logger().info(
            "Face Controller Ready. Move your head to drive (auto baseline). "
            "Neutral position = stop."
        )
        # Safety: ensure motors start stopped
        self._publish_cmd('stop', force=True)
        self._vision_thread = threading.Thread(target=self._vision_loop, daemon=True)
        self._vision_thread.start()

    # ---------------- ROS callbacks ----------------

    def listener_callback(self, msg: Float64):
        distance = msg.data
        self.get_logger().info(f'Ultrasonic Reading: {distance:.2f} cm')

    # ---------------- Vision / command logic ----------------

    def _publish_cmd(self, cmd: str, force: bool = False):
        now = time.time()
        if not force:
            if cmd == self._current_cmd and (now - self._last_pub_time) < self._hold_interval:
                return

        msg = String()
        msg.data = cmd
        self.publisher.publish(msg)
        self._current_cmd = cmd
        self._last_pub_time = now
        self.get_logger().info(f"Sending: {cmd}")

    @staticmethod
    def _compute_face_metrics(face_landmarks, w: int, h: int) -> Tuple[float, float, float, Tuple[int, int], Tuple[int, int], Tuple[int, int]]:
        """
        Returns:
            mean_x, mean_y (normalised), ear_dist_norm (normalised width),
            plus pixel points for nose, left_ear, right_ear for debug.
        """
        n = len(face_landmarks)
        mean_x = sum(lm.x for lm in face_landmarks) / n
        mean_y = sum(lm.y for lm in face_landmarks) / n

        # Indices used in your face_detection.py
        nose = face_landmarks[1]
        left_ear = face_landmarks[234]
        right_ear = face_landmarks[454]

        ear_dist_norm = abs(right_ear.x - left_ear.x)  # normalised [0..1] approx

        nose_px = (int(nose.x * w), int(nose.y * h))
        left_px = (int(left_ear.x * w), int(left_ear.y * h))
        right_px = (int(right_ear.x * w), int(right_ear.y * h))
        return mean_x, mean_y, ear_dist_norm, nose_px, left_px, right_px

    def _maybe_update_baseline(self, mean_x: float, mean_y: float, ear_dist: float):
        """Auto-calibrate baseline by averaging the first N frames where a face is present."""
        self._baseline_buf.append((mean_x, mean_y, ear_dist))
        self._baseline_last_seen_time = time.time()

        if self._baseline is None and len(self._baseline_buf) >= self._baseline_frames:
            bx = sum(v[0] for v in self._baseline_buf) / len(self._baseline_buf)
            by = sum(v[1] for v in self._baseline_buf) / len(self._baseline_buf)
            bz = sum(v[2] for v in self._baseline_buf) / len(self._baseline_buf)
            self._baseline = (bx, by, bz)
            self.get_logger().info(
                f"Baseline set (auto): mean_x={bx:.3f}, mean_y={by:.3f}, ear_dist={bz:.3f}"
            )

    def _baseline_is_stale(self) -> bool:
        if self._baseline is None:
            return False
        if self._baseline_last_seen_time is None:
            return True
        return (time.time() - self._baseline_last_seen_time) > self._baseline_max_staleness

    def _decide_command(self, mean_x: float, mean_y: float, ear_dist: float) -> Optional[str]:
        """
        Determine command based on deviation from baseline.
        Returns:
            command string or None (meaning "no update")
        """
        if self._baseline is None:
            return None

        bx, by, bz = self._baseline
        dx = mean_x - bx
        dy = mean_y - by

        # Relative depth change (avoid divide-by-zero)
        if bz > 1e-6:
            dz_rel = (ear_dist - bz) / bz
        else:
            dz_rel = 0.0

        abs_dx = abs(dx)
        abs_dy = abs(dy)
        abs_dz = abs(dz_rel)

        # Neutral zone => stop (but only if we were previously moving)
        if max(abs_dx, abs_dy) < self._xy_return and abs_dz < self._z_return:
            if self._current_cmd not in (None, 'stop'):
                return 'stop'
            return None

        # Decide dominant axis among x, y, z (with their respective trigger thresholds)
        # Prefer xy movements (more intentional) unless depth is clearly dominant.
        cmd = None

        xy_triggered = max(abs_dx, abs_dy) > self._xy_thresh
        z_triggered = abs_dz > self._z_thresh

        if xy_triggered and (not z_triggered or max(abs_dx, abs_dy) >= (abs_dz * 1.2)):
            # Choose between horizontal vs vertical
            if abs_dy >= abs_dx:
                cmd = 'forward' if dy > self._xy_thresh else 'backward'
            else:
                cmd = 'right' if dx > self._xy_thresh else 'left'
        elif z_triggered:
            cmd = 'increase' if dz_rel > self._z_thresh else 'decrease'

        return cmd

    def _vision_loop(self):
        cap = cv2.VideoCapture(self._cam_index)
        if not cap.isOpened():
            self.get_logger().error(f"Could not open camera index {self._cam_index}.")
            if self._stop_on_face_lost:
                self._publish_cmd('stop', force=True)
            self._running = False
            return

        while self._running and rclpy.ok():
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.01)
                continue

            if self._flip:
                frame = cv2.flip(frame, 1)

            h, w, _ = frame.shape
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            results = self._detector.detect(mp_image)

            now = time.time()

            if results.face_landmarks:
                self._last_face_time = now

                face_landmarks = results.face_landmarks[0]
                mean_x, mean_y, ear_dist, nose_px, left_px, right_px = self._compute_face_metrics(face_landmarks, w, h)

                # Baseline
                self._maybe_update_baseline(mean_x, mean_y, ear_dist)

                # If baseline went stale (face absent too long earlier), reset and re-calibrate
                if self._baseline_is_stale():
                    self.get_logger().warn("Baseline stale (face absent too long). Resetting baseline.")
                    self._baseline = None
                    self._baseline_buf.clear()
                    if self._stop_on_face_lost and self._current_cmd != 'stop':
                        self._publish_cmd('stop', force=True)

                # Decide and publish
                cmd = self._decide_command(mean_x, mean_y, ear_dist)
                if cmd:
                    self._publish_cmd(cmd)

                # Debug overlay
                if self._show_video:
                    if self._baseline is None:
                        cv2.putText(frame, "Baseline: calibrating...", (10, 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                    else:
                        cv2.putText(frame, "Baseline: set", (10, 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

                    cv2.circle(frame, nose_px, 6, (255, 0, 255), -1)
                    cv2.circle(frame, left_px, 6, (0, 0, 255), -1)
                    cv2.circle(frame, right_px, 6, (0, 0, 255), -1)

                    cv2.putText(frame, f"cmd: {self._current_cmd}", (10, 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            else:
                # Face lost
                if self._stop_on_face_lost and self._last_face_time is not None:
                    if (now - self._last_face_time) > self._face_lost_timeout:
                        if self._current_cmd != 'stop':
                            self._publish_cmd('stop', force=True)

            if self._show_video:
                cv2.imshow('face controller', frame)
                # even though we don't use keyboard for control, allow quitting window safely
                if (cv2.waitKey(1) & 0xFF) == ord('q'):
                    break

        cap.release()
        if self._show_video:
            cv2.destroyAllWindows()

        self._running = False

    # ---------------- Cleanup ----------------

    def destroy_node(self):
        self._running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FaceController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
