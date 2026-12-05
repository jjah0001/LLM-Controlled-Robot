#!/usr/bin/env python3
"""Builds a map of the rooms from the LiDAR while Ratangga drives, like a robot vacuum.

Subscribes:
  /scan             sensor_msgs/LaserScan   (the LiDAR)
  /odom             nav_msgs/Odometry       (the motion controller's rough position)
Publishes (all in the "map" frame, which starts where the robot started):
  /map              nav_msgs/OccupancyGrid  (latched; -1 unknown, 0 free .. 100 wall)
  /mapper/pose      geometry_msgs/PoseStamped  (where the robot is on the map)
  /mapper/path      nav_msgs/Path           (where it has been)
  /mapper/scan      sensor_msgs/PointCloud2 (the latest scan, placed on the map)
Services:
  /mapper/reset     std_srvs/Trigger        (forget the map and start again from here)
  /mapper/save      std_srvs/Trigger        (save it as map_server .pgm + .yaml in save_dir)

RViz on another computer can show all of these with Fixed Frame set to "map"; the dashboard
(dashboard_node) draws them in a web browser. The mapping itself is in claude_ros/mapping.py.
"""
import datetime
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_srvs.srv import Trigger

from claude_ros import mapping, perception
from claude_ros.motion_controller_node import self_mask_triples

PATH_STEP_M = 0.05          # a new path point every 5 cm
PATH_MAX = 5000


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Mapper(Node):
    def __init__(self):
        super().__init__('mapper')
        p = self.declare_parameter
        p('resolution_m', 0.05)
        p('size_m', 30.0)
        p('max_range_m', 6.0)
        p('update_rate_hz', 4.0)
        p('publish_rate_hz', 1.0)
        p('scan_matching', True)
        p('max_turn_rate_for_mapping', 1.0)   # rad/s: faster spins smear the scan; skip them
        p('save_dir', '~/.ros/robot_memory/maps')
        p('map_frame', 'map')
        # The LiDAR mounting: the launch file copies these from the motion_controller section
        # of robot.yaml, so they only need setting in one place.
        p('lidar_yaw_offset_deg', 0.0)
        p('lidar_reverse', False)
        p('lidar_self_filter_m', 0.05)
        p('lidar_self_mask', [0.0])

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map = mapping.OccupancyMap(mapping.MapSettings(
            resolution=float(g('resolution_m')), size_m=float(g('size_m')),
            max_range_m=float(g('max_range_m'))))
        self.geom = perception.ScanGeometry(
            yaw_offset_rad=math.radians(float(g('lidar_yaw_offset_deg'))),
            reverse=bool(g('lidar_reverse')),
            self_filter_m=float(g('lidar_self_filter_m')),
            self_mask=self_mask_triples(g('lidar_self_mask')))
        self.matching = bool(g('scan_matching'))
        self.max_turn = float(g('max_turn_rate_for_mapping'))
        self.save_dir = os.path.expanduser(str(g('save_dir')))
        self.frame = str(g('map_frame'))

        self._scan = None                  # (angles, ranges) not yet put on the map
        self._odom = None                  # latest odometry pose (mapping.Pose)
        self._odom_t = -math.inf
        self._odom_rate = 0.0              # measured turn rate from the odometry, rad/s
        self._correction = mapping.Pose()  # map pose = correction o odometry pose
        self._pose = mapping.Pose()        # robot pose on the map
        self._matched_at = None            # odometry pose at the last scan match
        self._path = [(0.0, 0.0)]
        self._published_version = -1

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self._map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self._pose_pub = self.create_publisher(PoseStamped, '/mapper/pose', 10)
        self._path_pub = self.create_publisher(Path, '/mapper/path', latched)
        self._cloud_pub = self.create_publisher(PointCloud2, '/mapper/scan', 10)
        self.create_service(Trigger, '/mapper/reset', self._reset_srv)
        self.create_service(Trigger, '/mapper/save', self._save_srv)
        self.create_timer(1.0 / float(g('update_rate_hz')), self._update)
        self.create_timer(1.0 / float(g('publish_rate_hz')), self._publish_map)
        self.get_logger().info(
            f'Mapper ready: {self.map.s.size_m:.0f} m map at {100 * self.map.s.resolution:.0f} cm '
            f'per cell, scan matching {"on" if self.matching else "off"}.')

    # ── Inputs ────────────────────────────────────────────────────────────────

    def _scan_cb(self, msg: LaserScan):
        self._scan = perception.scan_to_polar(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
            self.geom)

    def _odom_cb(self, msg: Odometry):
        now = time.monotonic()
        p = msg.pose.pose
        pose = mapping.Pose(p.position.x, p.position.y, yaw_of(p.orientation))
        if self._odom is not None and now > self._odom_t:
            rate = abs(mapping.wrap(pose.theta - self._odom.theta)) / (now - self._odom_t)
            self._odom_rate = 0.7 * self._odom_rate + 0.3 * rate
        self._odom, self._odom_t = pose, now

    # ── Mapping ───────────────────────────────────────────────────────────────

    def _update(self):
        scan, self._scan = self._scan, None
        if scan is None or scan[0].size == 0:
            return
        odom_fresh = self._odom is not None and time.monotonic() - self._odom_t < 1.0
        if odom_fresh:
            guess = self._correction.compose(self._odom)
        else:
            guess = self._pose                 # no motion controller: scan matching alone
        if odom_fresh and self._odom_rate > self.max_turn:
            self._pose = guess                 # spinning fast: the scan is smeared, skip it
            self._publish_pose()
            return
        pose = guess
        moved = (self._matched_at is None or not odom_fresh
                 or self._odom.distance(self._matched_at) > 0.01
                 or abs(mapping.wrap(self._odom.theta - self._matched_at.theta)) > 0.01)
        if self.matching and moved:
            pose, _ = self.map.match(guess, *scan)
            self._matched_at = self._odom if odom_fresh else None
            if odom_fresh:
                self._correction = pose.compose(self._odom.inverse())
        self._pose = pose
        self.map.integrate(pose, *scan)
        last = self._path[-1]
        if math.hypot(pose.x - last[0], pose.y - last[1]) >= PATH_STEP_M:
            self._path.append((pose.x, pose.y))
            del self._path[:-PATH_MAX]
        self._publish_pose()
        self._publish_cloud(pose, scan)

    # ── Outputs ───────────────────────────────────────────────────────────────

    def _stamped(self, msg):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        return msg

    def _pose_msg(self, x, y, theta=0.0) -> PoseStamped:
        ps = self._stamped(PoseStamped())
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z = math.sin(theta / 2.0)
        ps.pose.orientation.w = math.cos(theta / 2.0)
        return ps

    def _publish_pose(self):
        self._pose_pub.publish(self._pose_msg(self._pose.x, self._pose.y, self._pose.theta))

    def _publish_cloud(self, pose: mapping.Pose, scan):
        x, y = mapping.OccupancyMap.endpoints(pose, *scan)
        pts = np.zeros((x.size, 3), dtype=np.float32)
        pts[:, 0], pts[:, 1] = x, y
        cloud = self._stamped(PointCloud2())
        cloud.height, cloud.width = 1, int(x.size)
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate('xyz')]
        cloud.is_bigendian, cloud.is_dense = False, True
        cloud.point_step, cloud.row_step = 12, 12 * int(x.size)
        cloud.data = pts.tobytes()
        self._cloud_pub.publish(cloud)

    def _publish_map(self):
        if self.map.version == self._published_version:
            return
        self._published_version = self.map.version
        grid, ox, oy = self.map.occupancy()
        msg = self._stamped(OccupancyGrid())
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(self.map.s.resolution)
        msg.info.height, msg.info.width = grid.shape
        msg.info.origin.position.x, msg.info.origin.position.y = float(ox), float(oy)
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.reshape(-1).tobytes()
        self._map_pub.publish(msg)
        path = self._stamped(Path())
        path.poses = [self._pose_msg(px, py) for px, py in self._path]
        self._path_pub.publish(path)

    # ── Services ──────────────────────────────────────────────────────────────

    def _reset_srv(self, _request, response):
        self.map.reset()
        # Start the new map where the robot is now, facing the way it faces now.
        if self._odom is not None:
            self._correction = self._odom.inverse()
        self._pose, self._matched_at = mapping.Pose(), None
        self._path = [(0.0, 0.0)]
        self._published_version = -1
        self.get_logger().info('Map cleared: starting a new one from here.')
        response.success, response.message = True, 'Map cleared.'
        return response

    def _save_srv(self, _request, response):
        grid, ox, oy = self.map.occupancy()
        name = datetime.datetime.now().strftime('map_%Y-%m-%d_%H-%M-%S')
        try:
            pgm, yml = mapping.save_map(os.path.join(self.save_dir, name), grid,
                                        self.map.s.resolution, (ox, oy))
        except OSError as e:
            response.success, response.message = False, f'Could not save the map: {e}'
            return response
        self.get_logger().info(f'Map saved: {yml}')
        response.success, response.message = True, yml
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Mapper()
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
