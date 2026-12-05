#!/usr/bin/env python3
"""Ratangga's dashboard: a desktop window for a laptop with ROS 2, on the robot's Wi-Fi.

    ros2 launch claude_ros dashboard.launch.py            # the window (add rviz:=true for RViz)
    ros2 launch claude_ros dashboard.launch.py demo:=true # try it with a simulated robot

It is an ordinary ROS 2 node, so it finds the robot over the network by itself (same Wi-Fi,
same ROS_DOMAIN_ID). It shows the map the robot builds as it drives (like a robot vacuum
app), its camera, its sensors and what it thinks and says, and lets you give it missions,
stop it, switch its floor mode and save or clear the map.

Subscribes:
  /perception/summary          std_msgs/String       (motion controller: sensors, speed, flags)
  /claude/mission_status       std_msgs/String       (latched JSON {mission, status, detail})
  /claude/decision, /claude/say, /claude/note   std_msgs/String  (the Claude agent)
  /motor_driver/power          std_msgs/String       (latched JSON: floor mode)
  /map                         nav_msgs/OccupancyGrid  (mapper)
  /mapper/pose                 geometry_msgs/PoseStamped
  /mapper/path                 nav_msgs/Path
  /mapper/scan                 sensor_msgs/PointCloud2
  /camera/preview/compressed   sensor_msgs/CompressedImage  (camera_preview, while shown)
Publishes:
  /claude/mission              std_msgs/String       (missions you type; "stop")
  /claude/intent               std_msgs/String       (a stop, when you press STOP)
  /motor_driver/surface        std_msgs/String       (floor mode buttons)
Calls:
  /mapper/reset, /mapper/save  std_srvs/Trigger
"""
import collections
import datetime
import json
import math
import os
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger

from claude_ros import dashboard as dash, intent as intent_mod

try:        # the Qt binding rqt uses; comes with ROS 2 Desktop
    from python_qt_binding.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
    from python_qt_binding.QtGui import (QColor, QFont, QImage, QKeySequence, QPainter,
                                         QPainterPath, QPen, QPixmap, QPolygonF, QTransform)
    from python_qt_binding.QtWidgets import (
        QApplication, QButtonGroup, QCheckBox, QFileDialog, QFrame, QGridLayout, QGroupBox,
        QHBoxLayout, QLabel, QLineEdit, QListWidget, QListWidgetItem, QMainWindow,
        QMessageBox, QPushButton, QShortcut, QSizePolicy, QSplitter, QVBoxLayout, QWidget)
except ImportError:
    from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
    from PyQt5.QtGui import (QColor, QFont, QImage, QKeySequence, QPainter, QPainterPath, QPen,
                             QPixmap, QPolygonF, QTransform)
    from PyQt5.QtWidgets import (
        QApplication, QButtonGroup, QCheckBox, QFileDialog, QFrame, QGridLayout, QGroupBox,
        QHBoxLayout, QLabel, QLineEdit, QListWidget, QListWidgetItem, QMainWindow,
        QMessageBox, QPushButton, QShortcut, QSizePolicy, QSplitter, QVBoxLayout, QWidget)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
STALE_S = 2.0               # a source silent this long shows as offline
ROBOT_RADIUS_M = 0.12
QUICK_MISSIONS = ('Explore the house', 'Find a ball', 'Go to the kitchen',
                  'Go back to where you started')
LOG_COLOURS = {'decision': '#c9d1d9', 'say': '#7ee787', 'note': '#d2a8ff',
               'mission': '#58a6ff', 'you': '#ffa657', 'error': '#ff7b72'}

STYLE = """
QMainWindow, QWidget { background: #0d1117; color: #c9d1d9; font-size: 13px; }
QGroupBox { border: 1px solid #30363d; border-radius: 8px; margin-top: 14px; padding: 8px; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; color: #8b949e;
                   font-weight: bold; }
QPushButton { background: #21262d; border: 1px solid #30363d; border-radius: 6px;
              padding: 5px 10px; }
QPushButton:hover { background: #30363d; }
QPushButton:checked { background: #1f6feb; border-color: #388bfd; color: white; }
QPushButton#stop { background: #da3633; border: 2px solid #ff7b72; color: white;
                   font-size: 18px; font-weight: bold; padding: 8px 28px; border-radius: 8px; }
QPushButton#stop:hover { background: #f85149; }
QPushButton#send { background: #238636; border-color: #2ea043; color: white; }
QPushButton#danger { color: #ff7b72; }
QLineEdit { background: #010409; border: 1px solid #30363d; border-radius: 6px; padding: 6px; }
QListWidget { background: #010409; border: 1px solid #30363d; border-radius: 6px; }
QLabel#tileValue { font-size: 18px; font-weight: bold; color: #e6edf3; }
QLabel#tileName { color: #8b949e; font-size: 11px; }
QFrame#tile { background: #161b22; border: 1px solid #30363d; border-radius: 6px; }
QStatusBar { color: #8b949e; }
"""


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RobotLink(Node):
    """The ROS side: keeps the latest of everything for the window, and sends commands."""

    def __init__(self):
        super().__init__('dashboard')
        self.declare_parameter('preview_topic', '/camera/preview/compressed')
        self.declare_parameter('log_length', 300)
        self.preview_topic = str(self.get_parameter('preview_topic').value)
        self.log = dash.EventLog(int(self.get_parameter('log_length').value))
        self.results = collections.deque(maxlen=20)   # replies for the status bar
        self.want_camera = True
        self._lock = threading.Lock()
        self.summary, self.summary_t = {}, -math.inf
        self.status = {'mission': '', 'status': 'unknown', 'detail': ''}
        self.status_t = time.time()
        self.power = {}
        self.pose, self.pose_t = None, -math.inf
        self.scan = np.zeros((0, 2))
        self.path, self.path_version = [], 0
        self.grid, self.grid_info, self.map_version = None, None, 0
        self.frame, self.frame_version, self.frame_t = b'', 0, -math.inf

        sub = self.create_subscription
        sub(String, '/perception/summary', self._summary_cb, 10)
        sub(String, '/claude/mission_status', self._status_cb, LATCHED)
        sub(String, '/claude/decision', self._decision_cb, 10)
        sub(String, '/claude/say', lambda m: self.log.add('say', m.data), 10)
        sub(String, '/claude/note', lambda m: self.log.add('note', m.data), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub(String, '/motor_driver/power', self._power_cb, latched)
        sub(OccupancyGrid, '/map', self._map_cb, latched)
        sub(PoseStamped, '/mapper/pose', self._pose_cb, 10)
        sub(Path, '/mapper/path', self._path_cb, latched)
        sub(PointCloud2, '/mapper/scan', self._cloud_cb, qos_profile_sensor_data)
        self._camera_sub = None
        self.create_timer(0.5, self._manage_camera)

        self._mission_pub = self.create_publisher(String, '/claude/mission', 10)
        self._intent_pub = self.create_publisher(String, '/claude/intent', 10)
        self._surface_pub = self.create_publisher(String, '/motor_driver/surface', 10)
        self._mapper_clients = {'reset': self.create_client(Trigger, '/mapper/reset'),
                                'save': self.create_client(Trigger, '/mapper/save')}

    # ── Inputs (ROS thread) ───────────────────────────────────────────────────

    def _summary_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            self.summary, self.summary_t = data, time.monotonic()

    def _status_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        new = {'mission': data.get('mission') or '', 'status': data.get('status') or 'unknown',
               'detail': data.get('detail') or ''}
        with self._lock:
            changed = (new['status'], new['mission']) != (self.status['status'],
                                                          self.status['mission'])
            self.status = new
            if changed:
                self.status_t = time.time()
        if changed:
            self.log.add('mission', {
                'working': f'Mission started: {new["mission"]}',
                'done': f'Mission done: {new["detail"]}',
                'cannot': f'Mission could not be done: {new["detail"]}',
                'waiting': 'Waiting for a mission'}.get(new['status'], new['status']))

    def _decision_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.log.add('decision', str(d.get('reason', '')), motion=str(d.get('motion', '')),
                     plan=str(d.get('plan', '')), latency_s=d.get('latency_s'))

    def _power_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            self.power = data if isinstance(data, dict) else {}

    def _map_cb(self, msg):
        grid = np.frombuffer(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        info = {'resolution': msg.info.resolution, 'width': msg.info.width,
                'height': msg.info.height,
                'origin': (msg.info.origin.position.x, msg.info.origin.position.y)}
        with self._lock:
            self.grid, self.grid_info = grid.copy(), info
            self.map_version += 1

    def _pose_cb(self, msg):
        p = msg.pose
        with self._lock:
            self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
            self.pose_t = time.monotonic()

    def _path_cb(self, msg):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        with self._lock:
            self.path, self.path_version = pts, self.path_version + 1

    def _cloud_cb(self, msg):
        offsets = {f.name: f.offset for f in msg.fields}
        if 'x' not in offsets or 'y' not in offsets or msg.is_bigendian:
            return
        xy = dash.cloud_xy(msg.data, msg.width, msg.height, msg.point_step,
                           offsets['x'], offsets['y'])
        with self._lock:
            self.scan = xy

    def _frame_cb(self, msg):
        with self._lock:
            self.frame, self.frame_t = bytes(msg.data), time.monotonic()
            self.frame_version += 1

    def _manage_camera(self):
        """Receive the camera only while it is shown, to spare the Wi-Fi."""
        if self.want_camera and self._camera_sub is None:
            self._camera_sub = self.create_subscription(
                CompressedImage, self.preview_topic, self._frame_cb, qos_profile_sensor_data)
        elif not self.want_camera and self._camera_sub is not None:
            self.destroy_subscription(self._camera_sub)
            self._camera_sub = None

    # ── For the window (Qt thread) ────────────────────────────────────────────

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            return {
                'summary': self.summary, 'status': self.status, 'status_t': self.status_t,
                'power': self.power, 'pose': self.pose, 'scan': self.scan,
                'path': self.path, 'path_version': self.path_version,
                'grid': self.grid, 'grid_info': self.grid_info,
                'map_version': self.map_version,
                'frame': self.frame, 'frame_version': self.frame_version,
                'online': {
                    'controller': now - self.summary_t < STALE_S,
                    'mapper': now - self.pose_t < STALE_S,
                    'agent': self._mission_pub.get_subscription_count() > 0,
                    'camera': now - self.frame_t < STALE_S,
                },
            }

    def send_mission(self, text: str) -> str:
        text = dash.mission_from(text)
        if not text:
            return 'Type a mission first.'
        if self._mission_pub.get_subscription_count() == 0:
            return ('No Claude agent is listening: is the robot running, on the same Wi-Fi '
                    'and ROS_DOMAIN_ID (see the README, "Dashboard")?')
        self._mission_pub.publish(String(data=text))
        self.log.add('you', f'Mission: {text}')
        return 'Mission sent.'

    def stop(self) -> str:
        self._intent_pub.publish(String(data=intent_mod.encode(
            intent_mod.stop_intent('STOP pressed on the dashboard'))))
        self._mission_pub.publish(String(data='stop'))
        self.log.add('you', 'STOP')
        return 'Stop sent.'

    def set_floor(self, surface: str) -> str:
        if surface not in dash.FLOORS:
            return f'Unknown floor mode {surface!r}.'
        self._surface_pub.publish(String(data=surface))
        self.log.add('you', f'Floor mode: {surface.replace("_", " ")}')
        return f'Switching to {surface.replace("_", " ")} mode.'

    def call_mapper(self, which: str) -> str:
        client = self._mapper_clients[which]
        if not client.service_is_ready():
            return 'The mapper is not running on the robot.'
        future = client.call_async(Trigger.Request())

        def done(f):
            res = f.result()
            if res is None:
                self.results.append('The mapper did not answer.')
                return
            if which == 'save' and res.success:
                text = f'Map saved on the robot: {res.message}'
            else:
                text = res.message
            self.results.append(text)
            self.log.add('you' if res.success else 'error', text)
        future.add_done_callback(done)
        return 'Asking the mapper…'


class MapView(QWidget):
    """The map, the route, the latest LiDAR scan and the robot, with pan and zoom."""

    follow_changed = pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(360, 300)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.image = None           # QImage of the map
        self.rect_m = None          # (origin_x, origin_y, width_m, height_m)
        self.pose = None
        self.path = []
        self.scan = np.zeros((0, 2))
        self.cx, self.cy, self.scale = 0.0, 0.0, 60.0
        self.follow = True
        self._drag = None

    # ── Data ──
    def set_map(self, grid, info):
        argb = np.ascontiguousarray(dash.grid_to_argb(grid))
        h, w = argb.shape
        self.image = QImage(argb.data, w, h, 4 * w, QImage.Format_ARGB32).copy()
        res = info['resolution']
        self.rect_m = (info['origin'][0], info['origin'][1], w * res, h * res)

    def set_follow(self, on: bool):
        self.follow = on
        self.update()

    def fit(self):
        if self.rect_m is None:
            return
        ox, oy, w, h = self.rect_m
        self.cx, self.cy, self.scale = dash.fit_view((ox, oy), w, h, self.width(), self.height())
        self.follow = False
        self.follow_changed.emit(False)
        self.update()

    def zoom(self, factor: float):
        self.scale = dash.clamp_scale(self.scale * factor)
        self.update()

    # ── Drawing ──
    def _transform(self) -> QTransform:
        if self.follow and self.pose is not None:
            self.cx, self.cy = self.pose[0], self.pose[1]
        t = QTransform()
        t.translate(self.width() / 2.0, self.height() / 2.0)
        t.scale(self.scale, -self.scale)
        t.translate(-self.cx, -self.cy)
        return t

    def paintEvent(self, _event):  # noqa: N802 - Qt's naming
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#0b1117'))
        t = self._transform()
        p.setTransform(t)
        self._grid_lines(p)
        if self.image is not None:
            ox, oy, w, h = self.rect_m
            p.setRenderHint(QPainter.SmoothPixmapTransform, False)
            p.drawImage(QRectF(ox, oy, w, h), self.image)
        if len(self.path) > 1:
            route = QPainterPath(QPointF(*self.path[0]))
            for x, y in self.path[1:]:
                route.lineTo(x, y)
            pen = QPen(QColor('#ffd166'), 2)
            pen.setCosmetic(True)
            p.setPen(pen)
            p.drawPath(route)
        if len(self.scan):
            pen = QPen(QColor('#ff5d73'), 3)
            pen.setCosmetic(True)
            p.setPen(pen)
            p.drawPoints(QPolygonF([QPointF(float(x), float(y)) for x, y in self.scan]))
        p.resetTransform()
        self._markers(p, t)
        self._overlay(p)

    def _grid_lines(self, p):
        half_w, half_h = self.width() / 2.0 / self.scale, self.height() / 2.0 / self.scale
        step = 1.0 if self.scale > 15 else 5.0
        pen = QPen(QColor('#161f2a'), 1)
        pen.setCosmetic(True)
        p.setPen(pen)
        x = math.floor((self.cx - half_w) / step) * step
        while x <= self.cx + half_w:
            p.drawLine(QPointF(x, self.cy - half_h), QPointF(x, self.cy + half_h))
            x += step
        y = math.floor((self.cy - half_h) / step) * step
        while y <= self.cy + half_h:
            p.drawLine(QPointF(self.cx - half_w, y), QPointF(self.cx + half_w, y))
            y += step

    def _markers(self, p, t):
        home = t.map(QPointF(0.0, 0.0))
        p.setPen(QPen(QColor('#0b1117'), 2))
        p.setBrush(QColor('#3fb950'))
        p.drawEllipse(home, 6, 6)
        if self.pose is None:
            return
        x, y, th = self.pose
        c = t.map(QPointF(x, y))
        r = max(8.0, ROBOT_RADIUS_M * self.scale)
        p.setPen(QPen(QColor('#0b1117'), 2))
        p.setBrush(QColor('#f0f6fc'))
        p.drawEllipse(c, r, r)
        # Heading arrow (screen y points down, so the angle flips).
        tip = QPointF(c.x() + 1.6 * r * math.cos(th), c.y() - 1.6 * r * math.sin(th))
        left = QPointF(c.x() + 0.7 * r * math.cos(th + 2.3), c.y() - 0.7 * r * math.sin(th + 2.3))
        right = QPointF(c.x() + 0.7 * r * math.cos(th - 2.3), c.y() - 0.7 * r * math.sin(th - 2.3))
        p.setBrush(QColor('#2f81f7'))
        p.drawPolygon(QPolygonF([tip, left, c, right]))

    def _overlay(self, p):
        p.setFont(QFont(self.font().family(), 9))
        # Scale bar, bottom left.
        length = dash.scale_bar_m(self.scale)
        px = length * self.scale
        y = self.height() - 18
        p.setPen(QPen(QColor('#c9d1d9'), 2))
        p.drawLine(QPointF(14, y), QPointF(14 + px, y))
        p.drawLine(QPointF(14, y - 4), QPointF(14, y + 4))
        p.drawLine(QPointF(14 + px, y - 4), QPointF(14 + px, y + 4))
        label = f'{length:g} m' if length >= 1 else f'{100 * length:g} cm'
        p.drawText(QPointF(20 + px, y + 4), label)
        # Legend, top left.
        items = (('#244a75', 'floor'), ('#9cc9ff', 'wall'), ('#ff5d73', 'LiDAR now'),
                 ('#ffd166', 'route'), ('#3fb950', 'start'))
        x = 12
        for colour, name in items:
            p.fillRect(QRectF(x, 10, 10, 10), QColor(colour))
            p.setPen(QColor('#8b949e'))
            p.drawText(QPointF(x + 14, 19), name)
            x += 24 + p.fontMetrics().horizontalAdvance(name)
        if self.image is None:
            p.setPen(QColor('#8b949e'))
            p.drawText(self.rect(), Qt.AlignCenter,
                       'No map yet.\nIt appears once the mapper on the robot sees the LiDAR.')

    # ── Mouse ──
    def mousePressEvent(self, e):  # noqa: N802
        self._drag = e.pos()

    def mouseMoveEvent(self, e):  # noqa: N802
        if self._drag is None:
            return
        d = e.pos() - self._drag
        self._drag = e.pos()
        if self.follow:
            self.follow = False
            self.follow_changed.emit(False)
        self.cx -= d.x() / self.scale
        self.cy += d.y() / self.scale
        self.update()

    def mouseReleaseEvent(self, _e):  # noqa: N802
        self._drag = None

    def wheelEvent(self, e):  # noqa: N802
        factor = 1.15 ** (e.angleDelta().y() / 120.0)
        if self.follow:
            self.zoom(factor)
            return
        pos = e.pos()
        inv, _ = self._transform().inverted()
        w = inv.map(QPointF(pos))
        self.cx, self.cy, self.scale = dash.zoom_about(self.cx, self.cy, self.scale, factor,
                                                       w.x(), w.y())
        self.update()


class Dashboard(QMainWindow):
    def __init__(self, link: RobotLink):
        super().__init__()
        self.link = link
        self.setWindowTitle('Ratangga dashboard')
        self.resize(1280, 800)
        self.setStyleSheet(STYLE)
        self._seen = {'map': 0, 'path': 0, 'frame': 0, 'log': 0}

        root = QWidget()
        outer = QVBoxLayout(root)
        outer.addLayout(self._top_bar())
        split = QSplitter(Qt.Horizontal)
        split.addWidget(self._map_panel())
        split.addWidget(self._side_panel())
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([760, 500])
        outer.addWidget(split, 1)
        self.setCentralWidget(root)
        QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self._stop)
        self.statusBar().addPermanentWidget(QLabel('Esc = STOP  '))
        self.statusBar().showMessage('Looking for the robot on the network…')
        self._found = False

        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(100)

    # ── Layout ──
    def _top_bar(self):
        bar = QHBoxLayout()
        title = QLabel('Ratangga')
        title.setStyleSheet('font-size: 20px; font-weight: bold; color: #e6edf3;')
        bar.addWidget(title)
        self.online = QLabel()
        bar.addWidget(self.online, 1)
        stop = QPushButton('STOP')
        stop.setObjectName('stop')
        stop.setToolTip('Stop the robot now (Esc)')
        stop.clicked.connect(self._stop)
        bar.addWidget(stop)
        return bar

    def _map_panel(self):
        box = QGroupBox('Map')
        lay = QVBoxLayout(box)
        tools = QHBoxLayout()
        self.follow = QPushButton('Follow robot')
        self.follow.setCheckable(True)
        self.follow.setChecked(True)
        self.mapview = MapView()
        self.follow.toggled.connect(self.mapview.set_follow)
        self.mapview.follow_changed.connect(self.follow.setChecked)
        tools.addWidget(self.follow)
        for text, slot in (('Fit', self.mapview.fit), ('+', lambda: self.mapview.zoom(1.3)),
                           ('−', lambda: self.mapview.zoom(1 / 1.3))):
            b = QPushButton(text)
            b.clicked.connect(slot)
            tools.addWidget(b)
        tools.addStretch(1)
        for text, tip, slot in (
                ('Save map', 'Save it on the robot as .pgm + .yaml (map_server format)',
                 lambda: self._message(self.link.call_mapper('save'))),
                ('Save picture…', 'Save what you see here as a PNG on this computer',
                 self._save_picture),
                ('Clear map', 'Forget the map and start a new one from where the robot is',
                 self._clear_map)):
            b = QPushButton(text)
            b.setToolTip(tip)
            if text == 'Clear map':
                b.setObjectName('danger')
            b.clicked.connect(slot)
            tools.addWidget(b)
        lay.addLayout(tools)
        lay.addWidget(self.mapview, 1)
        return box

    def _side_panel(self):
        panel = QWidget()
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(self._mission_box())
        top = QHBoxLayout()
        top.addWidget(self._camera_box(), 1)
        top.addWidget(self._robot_box(), 1)
        lay.addLayout(top)
        lay.addWidget(self._log_box(), 1)
        return panel

    def _mission_box(self):
        box = QGroupBox('Mission')
        lay = QVBoxLayout(box)
        row = QHBoxLayout()
        self.badge = QLabel('…')
        self.badge.setStyleSheet('border-radius: 9px; padding: 2px 10px; color: white;')
        row.addWidget(self.badge)
        self.mission_label = QLabel('Looking for the robot…')
        self.mission_label.setWordWrap(True)
        self.mission_label.setStyleSheet('font-size: 15px; color: #e6edf3;')
        row.addWidget(self.mission_label, 1)
        lay.addLayout(row)
        self.detail = QLabel()
        self.detail.setWordWrap(True)
        self.detail.setStyleSheet('color: #8b949e;')
        lay.addWidget(self.detail)
        row = QHBoxLayout()
        self.mission_edit = QLineEdit()
        self.mission_edit.setPlaceholderText('Tell Ratangga what to do, e.g. "Find a ball"')
        self.mission_edit.setMaxLength(dash.MAX_MISSION_CHARS)
        self.mission_edit.returnPressed.connect(self._send)
        row.addWidget(self.mission_edit, 1)
        send = QPushButton('Send')
        send.setObjectName('send')
        send.clicked.connect(self._send)
        row.addWidget(send)
        lay.addLayout(row)
        row = QHBoxLayout()
        for text in QUICK_MISSIONS:
            b = QPushButton(text)
            b.setStyleSheet('font-size: 11px; padding: 3px 8px;')
            b.clicked.connect(lambda _c=False, t=text: self._send(t))
            row.addWidget(b)
        row.addStretch(1)
        lay.addLayout(row)
        return box

    def _camera_box(self):
        box = QGroupBox('Camera')
        lay = QVBoxLayout(box)
        self.camera = QLabel('No picture yet')
        self.camera.setAlignment(Qt.AlignCenter)
        self.camera.setMinimumSize(240, 180)
        self.camera.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.camera.setStyleSheet('background: #010409; border-radius: 6px; color: #8b949e;')
        lay.addWidget(self.camera, 1)
        self.camera_on = QCheckBox('Show the camera')
        self.camera_on.setChecked(True)
        self.camera_on.toggled.connect(self._camera_toggled)
        lay.addWidget(self.camera_on)
        return box

    def _robot_box(self):
        box = QGroupBox('Robot')
        lay = QVBoxLayout(box)
        grid = QGridLayout()
        self.tiles = {}
        for i, (key, name) in enumerate((('front', 'clear ahead'), ('rear', 'clear behind'),
                                         ('ultra', 'ultrasonic'), ('speed', 'speed'),
                                         ('heading', 'heading'), ('pos', 'from start'))):
            tile = QFrame()
            tile.setObjectName('tile')
            t = QVBoxLayout(tile)
            t.setContentsMargins(6, 4, 6, 4)
            value = QLabel('–')
            value.setObjectName('tileValue')
            label = QLabel(name)
            label.setObjectName('tileName')
            t.addWidget(value)
            t.addWidget(label)
            grid.addWidget(tile, i // 2, i % 2)
            self.tiles[key] = value
        lay.addLayout(grid)
        row = QHBoxLayout()
        row.addWidget(QLabel('Floor:'))
        self.floor_group = QButtonGroup(self)
        self.floor_buttons = {}
        for surface, text in (('hard_floor', 'Hard floor'), ('carpet', 'Carpet')):
            b = QPushButton(text)
            b.setCheckable(True)
            b.clicked.connect(lambda _c=False, s=surface: self._message(self.link.set_floor(s)))
            self.floor_group.addButton(b)
            self.floor_buttons[surface] = b
            row.addWidget(b)
        lay.addLayout(row)
        self.flags = QLabel()
        self.flags.setWordWrap(True)
        lay.addWidget(self.flags)
        self.goal = QLabel()
        self.goal.setWordWrap(True)
        self.goal.setStyleSheet('color: #8b949e;')
        lay.addWidget(self.goal)
        lay.addStretch(1)
        return box

    def _log_box(self):
        box = QGroupBox('What Ratangga is doing (newest first)')
        lay = QVBoxLayout(box)
        self.log = QListWidget()
        self.log.setWordWrap(True)
        lay.addWidget(self.log)
        return box

    # ── Actions ──
    def _message(self, text: str):
        self.statusBar().showMessage(text, 8000)

    def _send(self, text=None):
        if not isinstance(text, str):
            text = self.mission_edit.text()
        reply = self.link.send_mission(text)
        if reply == 'Mission sent.':
            self.mission_edit.clear()
        self._message(reply)

    def _stop(self):
        self._message(self.link.stop())

    def _clear_map(self):
        if QMessageBox.question(self, 'Clear the map?',
                                'Forget the whole map and start a new one from where the '
                                'robot is now?') == QMessageBox.Yes:
            self._message(self.link.call_mapper('reset'))

    def _save_picture(self):
        name = datetime.datetime.now().strftime('ratangga_map_%Y-%m-%d_%H-%M.png')
        path, _ = QFileDialog.getSaveFileName(self, 'Save a picture of the map',
                                              os.path.expanduser(f'~/{name}'), 'PNG (*.png)')
        if path:
            self.mapview.grab().save(path)
            self._message(f'Saved {path}')

    def _camera_toggled(self, on: bool):
        self.link.want_camera = on
        if not on:
            self.camera.setPixmap(QPixmap())
            self.camera.setText('Camera hidden')

    # ── Refresh (10 times a second) ──
    def refresh(self):
        s = self.link.snapshot()
        self._show_online(s['online'])
        self._show_mission(s)
        self._show_map(s)
        self._show_camera(s)
        self._show_robot(s)
        self._show_log()
        while self.link.results:
            self._message(self.link.results.popleft())

    def _show_online(self, online):
        if online['controller'] and not self._found:
            self._found = True
            self._message('Connected to the robot.')
        parts = []
        for key, name in (('controller', 'robot'), ('mapper', 'mapper'), ('agent', 'Claude'),
                          ('camera', 'camera')):
            colour = '#3fb950' if online[key] else '#6e7681'
            parts.append(f'<span style="color:{colour}">●</span> {name}')
        self.online.setText('&nbsp;&nbsp;&nbsp;' + '&nbsp;&nbsp;&nbsp;'.join(parts))

    def _show_mission(self, s):
        status = s['status']
        label, colour = dash.status_style(status['status'])
        if status['status'] == 'working':
            secs = int(time.time() - s['status_t'])
            label += f' · {secs // 60}:{secs % 60:02d}'
        self.badge.setText(label)
        self.badge.setStyleSheet(f'background: {colour}; border-radius: 9px; '
                                 'padding: 2px 10px; color: white;')
        if status['status'] == 'unknown':
            self.mission_label.setText('No word from the robot yet.')
        else:
            self.mission_label.setText(status['mission'] or 'No mission: standing still.')
        detail = status['detail'] if status['status'] in ('done', 'cannot') else ''
        self.detail.setText(detail)
        self.detail.setVisible(bool(detail))

    def _show_map(self, s):
        view = self.mapview
        if s['map_version'] != self._seen['map'] and s['grid'] is not None:
            self._seen['map'] = s['map_version']
            first = view.image is None
            view.set_map(s['grid'], s['grid_info'])
            if first and not view.follow:
                view.fit()
        if s['path_version'] != self._seen['path']:
            self._seen['path'] = s['path_version']
            view.path = s['path']
        view.pose = s['pose']
        view.scan = s['scan'][::max(1, len(s['scan']) // 400)]
        view.update()

    def _show_camera(self, s):
        if not self.camera_on.isChecked() or s['frame_version'] == self._seen['frame']:
            if self.camera_on.isChecked() and not s['online']['camera'] and \
                    self._seen['frame'] == 0:
                self.camera.setText('No camera picture.\nIs camera_preview running on the robot?')
            return
        self._seen['frame'] = s['frame_version']
        img = QImage.fromData(s['frame'])
        if img.isNull():
            return
        self.camera.setPixmap(QPixmap.fromImage(img).scaled(
            self.camera.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def _show_robot(self, s):
        sm = s['summary']
        self.tiles['front'].setText(dash.metres(sm.get('front_clearance_m')))
        self.tiles['rear'].setText(dash.metres(sm.get('rear_clearance_m')))
        self.tiles['ultra'].setText(dash.metres(sm.get('ultrasonic_m')))
        v = (sm.get('velocity') or {}).get('linear_mps')
        self.tiles['speed'].setText('–' if v is None else f'{v:+.2f} m/s')
        h = (sm.get('heading') or {}).get('heading_deg')
        self.tiles['heading'].setText('–' if h is None else f'{h:+d}°')
        pose = s['pose']
        self.tiles['pos'].setText('–' if pose is None else f'{math.hypot(pose[0], pose[1]):.1f} m')
        surface = (s['power'] or {}).get('surface')
        for name, b in self.floor_buttons.items():
            b.setChecked(name == surface)
        flags = sm.get('controller_flags') or []
        bad = [f for f in flags if f.startswith(('blocked', 'emergency', 'cliff', 'no_',
                                                 'stalled', 'stuck'))]
        boost = sm.get('power_boost_pct')
        if boost:
            bad.append(f'motor power +{boost}%')
        if bad:
            self.flags.setText('<span style="color:#ff7b72">⚠ ' + ', '.join(bad) + '</span>')
        elif sm:
            sensors = [n for n, ok in (('LiDAR', sm.get('lidar_ok')),
                                       ('ultrasonic', sm.get('ultrasonic_ok'))) if not ok]
            self.flags.setText('<span style="color:#d29922">⚠ no ' + ' or '.join(sensors)
                               + '</span>' if sensors else
                               '<span style="color:#3fb950">✓ path clear</span>')
        else:
            self.flags.setText('')
        self.goal.setText(dash.goal_text(sm))

    def _show_log(self):
        for item in self.link.log.since(self._seen['log'], 100):
            self._seen['log'] = item['id']
            when = datetime.datetime.fromtimestamp(item['t']).strftime('%H:%M:%S')
            kind, text = item['kind'], item['text']
            if kind == 'decision':
                line = f'{when}  {item.get("motion", "")}  —  {text}'
                if item.get('plan'):
                    line += f'\n            Plan: {item["plan"]}'
            elif kind == 'say':
                line = f'{when}  Says: "{text}"'
            elif kind == 'note':
                line = f'{when}  Remembered: {text}'
            elif kind == 'you':
                line = f'{when}  You: {text}'
            else:
                line = f'{when}  {text}'
            entry = QListWidgetItem(line)
            entry.setForeground(QColor(LOG_COLOURS.get(kind, '#c9d1d9')))
            self.log.insertItem(0, entry)
        while self.log.count() > 300:
            self.log.takeItem(self.log.count() - 1)


def main(args=None):
    rclpy.init(args=args)
    link = RobotLink()
    executor = SingleThreadedExecutor()
    executor.add_node(link)
    spinner = threading.Thread(target=_spin, args=(executor,), daemon=True)
    spinner.start()
    app = QApplication(rclpy.utilities.remove_ros_args(sys.argv))
    window = Dashboard(link)
    window.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())   # Ctrl+C in the terminal closes it
    tick = QTimer()
    tick.timeout.connect(lambda: None)                    # lets Python see Ctrl+C
    tick.start(200)
    code = app.exec_()
    executor.shutdown()
    link.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    spinner.join(timeout=2.0)
    sys.exit(code)


def _spin(executor):
    try:
        executor.spin()
    except (ExternalShutdownException, Exception):  # noqa: BLE001 - window is closing
        pass


if __name__ == '__main__':
    main()
