#!/usr/bin/env python3
"""A small, Wi-Fi friendly copy of the camera for the laptop dashboard.

The raw camera image is about 0.9 MB per frame, far too much to send over Wi-Fi many times a
second. This node runs on the robot, shrinks the picture, encodes it as JPEG and publishes it
a few times a second, and only while something (the dashboard, rqt_image_view) subscribes.
With nobody watching it doesn't even subscribe to the camera, so it costs nothing.

Subscribes:  /camera/image_raw             sensor_msgs/Image (only while watched)
Publishes:   /camera/preview/compressed    sensor_msgs/CompressedImage (JPEG)
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class CameraPreview(Node):
    def __init__(self):
        super().__init__('camera_preview')
        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('preview_topic', '/camera/preview/compressed')
        p('fps', 5.0)
        p('width', 480)
        p('jpeg_quality', 70)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.image_topic = str(g('image_topic'))
        self.period = 1.0 / max(0.5, float(g('fps')))
        self.width = int(g('width'))
        self.quality = int(g('jpeg_quality'))
        self._bridge = CvBridge()
        self._pub = self.create_publisher(CompressedImage, str(g('preview_topic')), 2)
        self._sub = None
        self._last = 0.0
        self.create_timer(1.0, self._watchers)
        self.get_logger().info(f'Camera preview ready on {g("preview_topic")} '
                               f'({self.width} px wide, {1.0 / self.period:.0f} fps).')

    def _watchers(self):
        """Follow the camera only while someone subscribes to the preview."""
        watched = self._pub.get_subscription_count() > 0
        if watched and self._sub is None:
            self._sub = self.create_subscription(Image, self.image_topic, self._image_cb,
                                                 qos_profile_sensor_data)
        elif not watched and self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None

    def _image_cb(self, msg: Image):
        now = time.monotonic()
        if now - self._last < self.period:
            return
        self._last = now
        try:
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001 - one bad frame must not stop the preview
            self.get_logger().warn(f'Could not convert a camera frame: {e}',
                                   throttle_duration_sec=10.0)
            return
        h, w = img.shape[:2]
        if w > self.width:
            img = cv2.resize(img, (self.width, int(h * self.width / w)),
                             interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = buf.tobytes()
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CameraPreview()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:                            # a second Ctrl+C during clean-up is harmless
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
