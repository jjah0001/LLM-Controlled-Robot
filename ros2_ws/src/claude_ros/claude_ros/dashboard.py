"""Logic behind the laptop dashboard (no ROS or Qt imports, so it unit-tests anywhere).

dashboard_node.py is the window; this is what it shows and how: the event log, map colours,
the map view's zoom and fit, and the words for each reading.
"""
from __future__ import annotations

import collections
import math
import threading
import time

import numpy as np

MAX_MISSION_CHARS = 300
FLOORS = ('hard_floor', 'carpet')

# Map colours as 0xAARRGGBB (Qt's ARGB32): unknown is see-through, then floor, maybe-wall, wall.
UNKNOWN_ARGB = 0x00000000
FLOOR_ARGB = 0xFF244A75
MAYBE_ARGB = 0xFF3C608C
WALL_ARGB = 0xFF9CC9FF

# Mission status -> (label, colour) for the badge.
STATUS_STYLE = {
    'working': ('Working', '#2f81f7'),
    'done': ('Done', '#2ea043'),
    'cannot': ('Could not do it', '#d29922'),
    'waiting': ('Waiting for a mission', '#6e7681'),
}


class EventLog:
    """What happened, newest last, for the activity list. Thread-safe."""

    def __init__(self, maxlen: int = 300):
        self._items = collections.deque(maxlen=maxlen)
        self._lock = threading.Lock()
        self._next = 1

    def add(self, kind: str, text: str, **extra) -> dict:
        with self._lock:
            item = {'id': self._next, 't': time.time(), 'kind': kind, 'text': text, **extra}
            self._next += 1
            self._items.append(item)
            return item

    def since(self, last_id: int, limit: int = 100) -> list:
        """Entries newer than ``last_id``, at most the newest ``limit``."""
        with self._lock:
            new = [i for i in self._items if i['id'] > last_id]
        return new[-limit:]


def mission_from(text) -> str:
    """A typed mission, tidied; '' if there is none."""
    if not isinstance(text, str):
        return ''
    return ' '.join(text.split())[:MAX_MISSION_CHARS]


def status_style(status: str) -> tuple[str, str]:
    return STATUS_STYLE.get(status, ('Robot not seen yet', '#6e7681'))


def grid_to_argb(grid: np.ndarray) -> np.ndarray:
    """OccupancyGrid values (-1 unknown, 0-100) -> uint32 ARGB pixels, same rows and columns."""
    out = np.full(grid.shape, UNKNOWN_ARGB, dtype=np.uint32)
    out[(grid >= 0) & (grid < 35)] = FLOOR_ARGB
    out[(grid >= 35) & (grid < 65)] = MAYBE_ARGB
    out[grid >= 65] = WALL_ARGB
    return out


def cloud_xy(data: bytes, width: int, height: int, point_step: int, x_offset: int = 0,
             y_offset: int = 4) -> np.ndarray:
    """x, y of each point of a little-endian float32 PointCloud2, as an (N, 2) array."""
    n = int(width) * int(height)
    if n == 0 or point_step <= 0 or len(data) < n * point_step:
        return np.zeros((0, 2), dtype=np.float32)
    raw = np.frombuffer(bytes(data[:n * point_step]), dtype=np.uint8).reshape(n, point_step)
    x = raw[:, x_offset:x_offset + 4].copy().view('<f4').reshape(-1)
    y = raw[:, y_offset:y_offset + 4].copy().view('<f4').reshape(-1)
    xy = np.stack([x, y], axis=1)
    return xy[np.isfinite(xy).all(axis=1)]


def fit_view(origin, width_m: float, height_m: float, view_w: int, view_h: int,
             margin: float = 0.9) -> tuple[float, float, float]:
    """(centre_x, centre_y, pixels per metre) that shows the whole map in the view."""
    cx, cy = origin[0] + width_m / 2.0, origin[1] + height_m / 2.0
    scale = margin * min(view_w / max(width_m, 0.5), view_h / max(height_m, 0.5))
    return cx, cy, clamp_scale(scale)


def clamp_scale(scale: float) -> float:
    return max(5.0, min(800.0, scale))


def zoom_about(cx: float, cy: float, scale: float, factor: float, wx: float, wy: float):
    """Zoom by ``factor`` keeping the world point (wx, wy) under the mouse where it is."""
    new = clamp_scale(scale * factor)
    k = scale / new
    return wx + (cx - wx) * k, wy + (cy - wy) * k, new


def scale_bar_m(scale: float, target_px: float = 100.0) -> float:
    """A round length (1, 2 or 5 x 10^n m) about ``target_px`` long on screen."""
    raw = target_px / max(scale, 1e-6)
    power = 10.0 ** math.floor(math.log10(raw))
    for step in (1.0, 2.0, 5.0, 10.0):
        if raw <= step * power * 1.5:
            return step * power
    return 10.0 * power


def metres(value) -> str:
    """A distance reading for a tile: '1.24 m', 'clear', or '–' when unknown."""
    if value is None:
        return '–'
    if value == 'clear':
        return 'clear'
    try:
        return f'{float(value):.2f} m'
    except (TypeError, ValueError):
        return '–'


def goal_text(summary: dict) -> str:
    """One line on the fixed turn or distance in progress, or how the last one ended."""
    goal, last = summary.get('goal'), summary.get('last_goal')
    if goal:
        if goal.get('kind') == 'turn':
            return (f'Turning {goal["asked_deg"]:+d}°: {goal["so_far_deg"]:+d}° so far '
                    f'({goal["state"]})')
        return (f'Driving {goal["asked_m"]:+.2f} m: {goal["so_far_m"]:+.2f} m so far '
                f'({goal["state"]})')
    if last:
        if last.get('kind') == 'turn':
            return (f'Last turn: asked {last["asked_deg"]:+d}°, turned {last["turned_deg"]:+d}° '
                    f'({last["result"]})')
        return (f'Last drive: asked {last["asked_m"]:+.2f} m, drove {last["driven_m"]:+.2f} m '
                f'({last["result"]})')
    return ''
