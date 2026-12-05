#!/usr/bin/env python3
"""Save one picture from the robot camera (/camera/image_raw) as a JPEG, without a screen.

Usage (on the Pi, or on the laptop with the same ROS_DOMAIN_ID):
    python3 ~/LLM-Controlled-Robot/tools/camera_snapshot.py [file.jpg]   # default snapshot.jpg

The robot (camera_node) must be running. Reads /camera/image_raw, because
/camera/image_raw/compressed arrives empty with this camera setup.
"""
import sys

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    """Wait up to 10 s for one camera frame and save it."""
    out = sys.argv[1] if len(sys.argv) > 1 else 'snapshot.jpg'
    rclpy.init()
    node = rclpy.create_node('camera_snapshot')
    got = []
    node.create_subscription(Image, '/camera/image_raw', got.append, qos_profile_sensor_data)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=1.0)
        if got:
            break
    if not got:
        sys.exit('No picture in 10 s: is the robot running? (ros2 topic hz /camera/image_raw)')
    cv2.imwrite(out, CvBridge().imgmsg_to_cv2(got[0], 'bgr8'))
    print(f'Saved {out} ({got[0].width}x{got[0].height})')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
